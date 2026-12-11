#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'HELP'
Uso:
  ./scripts/robot.sh build
  ./scripts/robot.sh session PERFIL.yaml mapping|operation [MAPA.yaml] [--no-rviz]
  ./scripts/robot.sh bringup PERFIL.yaml mapping|operation [MAPA.yaml] [--no-rviz]
  ./scripts/robot.sh check PERFIL.yaml mapping|operation
  ./scripts/robot.sh save-map PERFIL.yaml PREFIXO
  ./scripts/robot.sh operator
  ./scripts/robot.sh teleop
  ./scripts/robot.sh sim mapping [headless:=true] [rviz:=false]
  ./scripts/robot.sh sim operation MAPA.yaml [rviz:=false]
  ./scripts/robot.sh obstacle detour|closed PARTICAO_GAZEBO
  ./scripts/robot.sh record DIRETORIO_NOVO
HELP
}

command="${1:-help}"
if [[ "$command" == help || "$command" == --help ]]; then
  usage
  exit 0
fi
shift
ROS_SETUP="${ROBOT_FABRIC_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
if [[ ! -r "$ROS_SETUP" ]]; then
  echo "ROS 2 Jazzy indisponível. Consulte docs/versions.md." >&2
  exit 1
fi
source "$ROS_SETUP"
if [[ "$command" == build ]]; then
  exec colcon build --symlink-install --base-paths src
fi
if [[ ! -r install/setup.bash ]]; then
  echo "Compile primeiro com ./scripts/robot.sh build." >&2
  exit 1
fi
source install/setup.bash

validate_mode() {
  if [[ "$1" != mapping && "$1" != operation ]]; then
    usage >&2
    exit 2
  fi
}

case "$command" in
  session|bringup|check|save-map)
    exec python3 scripts/session.py "$command" "$@"
    ;;
  sim)
    mode="${1:-}"
    validate_mode "$mode"
    shift
    args=("mode:=$mode")
    if [[ "$mode" == operation ]]; then
      [[ -f "${1:-}" ]] || { echo "Informe o YAML do mapa." >&2; exit 2; }
      args+=("map:=$(realpath -- "$1")")
      shift
    fi
    for option in "$@"; do
      case "$option" in
        rviz:=true|rviz:=false|headless:=true|headless:=false) ;;
        posegraph:=*)
          [[ "$mode" == mapping ]] || { echo "posegraph se aplica ao mapeamento." >&2; exit 2; }
          ;;
        *) echo "Opção de launch inválida: $option" >&2; exit 2 ;;
      esac
    done
    command -v gz >/dev/null || { echo "Instale Gazebo Harmonic e ros-jazzy-ros-gz." >&2; exit 1; }
    export GZ_PARTITION="delivery_${UID}_$$"
    printf 'Gazebo Transport GZ_PARTITION=%s\n' "$GZ_PARTITION"
    exec ros2 launch robot_fabric_sim gazebo.launch.py "${args[@]}" "$@"
    ;;
  operator) exec python3 scripts/delivery_console.py "$@" ;;
  teleop)
    # Mapping only. Velocity still crosses the smoother, monitor and motion gate.
    exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
      -p stamped:=false -p speed:=0.12 -p turn:=0.35 -r cmd_vel:=/cmd_vel_teleop
    ;;
  obstacle)
    [[ $# == 2 ]] || { usage >&2; exit 2; }
    case "$1" in
      detour|closed) scenario="$1" ;;
      *) usage >&2; exit 2 ;;
    esac
    [[ "$2" == delivery_* ]] || { echo "Informe a partição do log da simulação." >&2; exit 2; }
    export GZ_PARTITION="$2"
    exec ros2 run ros_gz_sim create -world factory \
      -file "$ROOT/src/robot_fabric_sim/worlds/barrier_${scenario}.sdf" \
      -name "validation_barrier_$scenario" -x 1.4 -y 0 -z 0
    ;;
  record)
    [[ $# == 1 ]] || { usage >&2; exit 2; }
    exec ros2 bag record -o "$1" /scan /scan_front /odom /tf /tf_static /clock /map /amcl_pose /plan \
      /cmd_vel_nav /cmd_vel_smoothed /cmd_vel_monitored /cmd_vel /robot/motion_status \
      /delivery/status /collision_monitor_state
    ;;
  *) usage >&2; exit 2 ;;
esac

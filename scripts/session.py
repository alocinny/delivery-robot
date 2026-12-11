#!/usr/bin/env python3
"""Run the bringup and the interactive console from one terminal."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic

import yaml

from robot_fabric_description.platform import load_runtime_profile


ROOT = Path(__file__).resolve().parents[1]
PROFILES = ROOT / 'src/robot_fabric_description/platforms'


def stop_launch(launch):
    if launch.poll() is not None:
        return
    if os.name == 'nt':
        launch.send_signal(signal.CTRL_BREAK_EVENT)
        try:
            launch.wait(timeout=12)
        except subprocess.TimeoutExpired:
            subprocess.run(['taskkill', '/PID', str(launch.pid), '/T', '/F'], check=False)
            launch.wait()
        return
    for interrupt, timeout in [(signal.SIGINT, 12), (signal.SIGTERM, 4)]:
        if launch.poll() is not None:
            return
        try:
            os.killpg(launch.pid, interrupt)
        except ProcessLookupError:
            launch.wait()
            return
        try:
            launch.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            continue
    if launch.poll() is None:
        os.killpg(launch.pid, signal.SIGKILL)
        launch.wait()


def verify_mapping_install():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory

    package = 'robot_fabric_navigation'
    launch = Path(get_package_share_directory(package)) / 'launch/navigation.launch.py'
    executable = Path(get_package_prefix(package)) / 'lib' / package / 'frontier_explorer'
    if os.name == 'nt':
        executable = executable.with_suffix('.exe')
    if (not executable.is_file() or not launch.is_file() or
            'frontier_explorer' not in launch.read_text(encoding='utf-8')):
        raise RuntimeError(
            f'O workspace ROS ativo em {executable.parents[2]} não tem o explorador instalado. '
            'Atualize a branch, recompile com -CompilarRos no Windows ou robot.sh build no Linux '
            'e abra outra sessão de mapeamento.'
        )


def wait_for_console_service(launch, mode, timeout=20.0):
    import rclpy
    from rclpy.context import Context
    from rclpy.signals import SignalHandlerOptions
    from std_srvs.srv import Trigger
    from robot_fabric_interfaces.srv import ListStations

    service, name = ((Trigger, '/exploration/start') if mode == 'mapping'
                     else (ListStations, '/stations/list'))
    context = Context()
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('delivery_session_probe', context=context)
    try:
        client = node.create_client(service, name)
        deadline = monotonic() + timeout
        while launch.poll() is None and monotonic() < deadline:
            if client.wait_for_service(timeout_sec=0.25):
                return True
        return False
    finally:
        node.destroy_node()
        context.try_shutdown()



def main():
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest='command', required=True)
    for command in ('session', 'bringup', 'check'):
        invocation = commands.add_parser(command)
        invocation.add_argument('profile', type=Path)
        invocation.add_argument('mode', choices=('mapping', 'operation'))
        if command != 'check':
            invocation.add_argument('map', type=Path, nargs='?')
            invocation.add_argument('--no-rviz', action='store_true')
            invocation.add_argument('--posegraph', type=Path)
    save = commands.add_parser('save-map')
    save.add_argument('profile', type=Path)
    save.add_argument('prefix')
    args = parser.parse_args()
    profile_file = args.profile.expanduser().resolve()
    try:
        profile = load_runtime_profile(PROFILES, profile_file)
    except (ValueError, OSError, yaml.YAMLError) as error:
        parser.error(str(error))
    sim_clock = profile['use_sim_time']
    if args.command == 'check':
        return subprocess.call(['ros2', 'run', 'robot_fabric_sim', 'check_bridge', '--ros-args',
                                '-p', f'simulation_clock:={str(sim_clock).lower()}',
                                '-p', f'require_map:={str(args.mode == "operation").lower()}',
                                '-p', f'scan_topic:={profile["topics"]["scan"]}'])
    if args.command == 'save-map':
        return subprocess.call([sys.executable, str(ROOT / 'scripts/save_map.py'), args.prefix,
                                '--use-sim-time', str(sim_clock).lower()])
    if args.mode == 'operation' and (args.map is None or not args.map.is_file()):
        parser.error('Informe o YAML do mapa para modo operation')
    if args.mode == 'mapping' and args.map is not None:
        parser.error('Use --posegraph para continuar um mapeamento anterior')
    if args.mode == 'operation' and args.posegraph is not None:
        parser.error('--posegraph se aplica ao mapeamento')
    launch_command = ['ros2', 'launch', 'robot_fabric_bringup', 'robot_fabric.launch.py',
                      f'profile:={profile_file}', f'mode:={args.mode}']
    if args.map is not None:
        launch_command.append(f'map:={args.map.resolve()}')
    if args.posegraph is not None:
        launch_command.append(f'posegraph:={args.posegraph.resolve()}')
    if args.no_rviz:
        launch_command.append('rviz:=false')
    if args.mode == 'mapping':
        try:
            verify_mapping_install()
        except (RuntimeError, LookupError, OSError) as error:
            parser.error(str(error))
    if args.command == 'bringup':
        return subprocess.call(launch_command)
    return run_session(args.mode, sim_clock, launch_command)


def run_session(mode, sim_clock, launch_command):
    directory = Path('.runtime/sessions')
    directory.mkdir(parents=True, exist_ok=True)
    now = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    logfile = directory / f'{now}-{mode}.log'
    console = [sys.executable, str(ROOT / 'scripts/delivery_console.py')]
    if mode == 'mapping':
        console += ['--mapping-clock', 'sim' if sim_clock else 'hardware']
    print(f'Log do bringup: {logfile}', flush=True)
    with logfile.open('x') as output:
        isolation = ({'creationflags': subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == 'nt'
                     else {'start_new_session': True})
        launch = subprocess.Popen(launch_command, stdout=output, stderr=subprocess.STDOUT, **isolation)
        operator = None
        previous = None
        try:
            if not wait_for_console_service(launch, mode):
                name = '/exploration/start' if mode == 'mapping' else '/stations/list'
                print(f'O serviço {name} não ficou disponível. '
                      f'Consulte {logfile} para ver qual nó falhou durante o bringup.',
                      file=sys.stderr, flush=True)
                return 1
            operator = subprocess.Popen(console)
            # Ctrl+C is handled by the console or teleop in the foreground group.
            previous = signal.signal(signal.SIGINT, lambda *_: None)
            while launch.poll() is None:
                try:
                    return operator.wait(timeout=0.2)
                except subprocess.TimeoutExpired:
                    continue
            print(f'Bringup encerrou. Consulte {logfile}.', file=sys.stderr, flush=True)
            return 1
        finally:
            if previous is not None:
                signal.signal(signal.SIGINT, previous)
            if operator is not None and operator.poll() is None:
                operator.terminate()
                operator.wait()
            stop_launch(launch)


if __name__ == '__main__':
    raise SystemExit(main())

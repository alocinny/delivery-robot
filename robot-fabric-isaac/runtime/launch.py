import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

root = Path(__file__).resolve().parents[1]
run = Path(os.environ["FACTORY_RUN"])
os.environ["ROS_LOG_DIR"] = str(run / "ros")
os.environ["ROS_DOMAIN_ID"] = "41"
platform_only = os.environ.get("FACTORY_PLATFORM_ONLY") == "1"
processes = []
def start(name,args,env=None):
    print("Iniciando",name,flush=True)
    with (run / (name+".log")).open("w") as log:
        p=subprocess.Popen(args,env=env,stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
    processes.append((name,p))
    return p
try:
    # Each restart has its own simulated clock. Keep all discovery and traffic
    # for this run on a private loopback router, including Isaac's native bridge.
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    endpoint = f'tcp/127.0.0.1:{port}'
    router_env = os.environ.copy()
    router_env["ZENOH_CONFIG_OVERRIDE"] = (
        f'listen/endpoints=["{endpoint}"];connect/endpoints=[];scouting/multicast/enabled=false'
    )
    os.environ["ZENOH_CONFIG_OVERRIDE"] = (
        f'connect/endpoints=["{endpoint}"];scouting/multicast/enabled=false'
    )
    (run/"zenoh-endpoint.txt").write_text(endpoint)
    start("zenoh",["ros2","run","rmw_zenoh_cpp","rmw_zenohd"],router_env)
    deadline = time.monotonic() + 20
    while True:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=.3):
                break
        except OSError:
            if processes[-1][1].poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError(f"Zenoh nao abriu {endpoint}. Consulte {run}/zenoh.log")
            time.sleep(.1)
    start("encoders",[sys.executable,str(root/"runtime/wheel_odometry.py"),"--ros-args","-p","use_sim_time:=true"])
    if platform_only:
        print(f"Plataforma ROS em {endpoint}, dominio 41. Logs em {run}", flush=True)
        start("lidar-tf", ["ros2", "run", "tf2_ros", "static_transform_publisher",
                           "--x", "0.283198", "--y", "0.018104", "--z", "0.180890",
                           "--frame-id", "base_link", "--child-frame-id", "lidar_front"])
    else:
        start("slam",["ros2","launch",str(root/"ros2_ws/src/factory_bringup/simulacao.launch.py")])
        start("rviz",["rviz2","-d",str(root/"runtime/factory.rviz"),"--ros-args","-p","use_sim_time:=true"])
    kit = Path(os.environ["isaac_sim_package_path"])
    native = {k:v for k,v in os.environ.items() if k.upper() in {
        "SYSTEMROOT","WINDIR","COMSPEC","PATHEXT","TEMP","TMP","USERPROFILE",
        "LOCALAPPDATA","APPDATA","PROGRAMDATA","PROGRAMFILES","PROGRAMFILES(X86)",
        "COMMONPROGRAMFILES","USERNAME","COMPUTERNAME","HOMEDRIVE","HOMEPATH",
        "ZENOH_CONFIG_OVERRIDE","FACTORY_MAP","FACTORY_SPAWN","FACTORY_RUN","FACTORY_PLATFORM_ONLY","NUMBER_OF_PROCESSORS","PROCESSOR_ARCHITECTURE"}}
    native["PATH"] = os.environ["DEMO_NATIVE_PATH"]
    bridge = kit/"exts/isaacsim.ros2.core/jazzy"
    native.update(ROS_DISTRO="jazzy",ROS_DOMAIN_ID="41",RMW_IMPLEMENTATION="rmw_zenoh_cpp")
    native["PATH"] = native["PATH"]+";"+str(bridge/"lib")
    native["DEMO_ROS_DLL"] = str(Path(sys.prefix)/"Library/bin")
    native["AMENT_PREFIX_PATH"] = os.environ.get("AMENT_PREFIX_PATH",str(Path(sys.prefix)/"Library"))
    start("isaac",[str(kit/"python.bat"),str(root/"runtime/scene.py")],native)
    if platform_only:
        while True:
            for name, process in processes:
                if process.poll() is not None:
                    raise RuntimeError(f"{name} terminou ({process.returncode}). Consulte {run}/{name}.log")
            time.sleep(.5)
    mission=subprocess.Popen([sys.executable,"-u",str(root/"ros2_ws/src/factory_missions/mission_manager.py"),"--ros-args","-p","use_sim_time:=true"])
    processes.append(("missao",mission))
    while mission.poll() is None:
        for name,p in processes[:-1]:
            if p.poll() is not None:
                raise RuntimeError(f"{name} terminou ({p.returncode}). Consulte {run}/{name}.log")
        time.sleep(.5)
    sys.exit(mission.returncode)
finally:
    for name,p in reversed(processes):
        if p.poll() is None:
            subprocess.run(["taskkill","/PID",str(p.pid),"/T","/F"],capture_output=True)

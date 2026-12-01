from pathlib import Path
from isaacsim import SimulationApp

app = SimulationApp({"headless": False})
try:
    import omni.usd
    from pxr import Sdf, Usd
    scene = Path(__file__).resolve().parents[1] / "assents/robots/iw_hub_demo.usd"
    layer = Sdf.Layer.FindOrOpen(str(scene))
    print("REFERENCIAS", layer.GetExternalReferences(), flush=True)
    stage = Usd.Stage.Open(str(scene))
    robot = stage.GetPrimAtPath("/World/iw_hub")
    print("ROBO", robot.IsValid(), flush=True)
    for prim in stage.Traverse():
        if prim.GetName() == "chassis" or prim.GetTypeName() == "OmniGraph":
            print(prim.GetPath(), flush=True)
finally:
    app.close()

import json
import os
import math
import time
from pathlib import Path
from isaacsim import SimulationApp

app = SimulationApp({"headless": False, "renderer": "RaytracedLighting", "anti_aliasing": 3, "extra_args":["--/app/vulkan=false"]})
import omni.usd
import omni.timeline
import omni.kit.app
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdLux

run = Path(os.environ["FACTORY_RUN"])
root = Path(__file__).resolve().parents[1]
dll_dir = os.environ["DEMO_ROS_DLL"]
os.environ["PATH"] += os.pathsep + dll_dir
dll_handle = os.add_dll_directory(dll_dir)
omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.ros2.bridge", True)
print("Bridge habilitado. Abrindo USD", flush=True)
ctx = omni.usd.get_context()
ctx.open_stage(str(root / "assets/robots/iw_hub_demo.usd"))
for _ in range(5):
    app.update()
while ctx.get_stage_loading_status()[2]:
    app.update()
app.reset_render_settings()
stage = ctx.get_stage()
stage.SetEditTarget(stage.GetSessionLayer())
# Kit can retain compiled graph nodes after USD deactivation. Redirect the built-in
# outputs before Play so only wheel measurements feed /odom and /tf.
for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/iw_hub/ROS_Odom")):
    topic=prim.GetAttribute("inputs:topicName")
    if topic:
        topic.Set("/simulator_only/"+prim.GetName())
drive=stage.GetPrimAtPath("/World/iw_hub/DriveGraph")
for prim in Usd.PrimRange(drive):
    radius=prim.GetAttribute("inputs:wheelRadius")
    track=prim.GetAttribute("inputs:wheelDistance")
    if radius and track and radius.Get() and track.Get():
        (run/"wheel-calibration.json").write_text(json.dumps(dict(radius=radius.Get(),track=track.Get())))
        break
else:
    raise RuntimeError("Geometria do acionamento diferencial ausente")
import omni.graph.core as og
import usdrt
keys=og.Controller.Keys
og.Controller.edit({"graph_path":"/World/WheelEncoders","evaluator_name":"execution"},{
    keys.CREATE_NODES:[("tick","omni.graph.action.OnPlaybackTick"),
                       ("context","isaacsim.ros2.bridge.ROS2Context"),
                       ("read","isaacsim.sensors.physics.IsaacReadJointState"),
                       ("pub","isaacsim.ros2.bridge.ROS2PublishJointState")],
    keys.CONNECT:[("context.outputs:context","pub.inputs:context"),("tick.outputs:tick","read.inputs:execIn"),("read.outputs:execOut","pub.inputs:execIn")]+
                 [(f"read.outputs:{port}",f"pub.inputs:{port}") for port in
                  ("jointNames","jointPositions","jointVelocities","jointEfforts","jointDofTypes","stageMetersPerUnit","sensorTime")],
    keys.SET_VALUES:[("context.inputs:useDomainIDEnvVar",False),("context.inputs:domain_id",41),("read.inputs:prim",[usdrt.Sdf.Path("/World/iw_hub")]),("pub.inputs:topicName","/wheel_states")]})
wheel_names = stage.GetPrimAtPath("/World/iw_hub/DriveGraph/ArrayNames")
wheel_names.GetAttribute("inputs:input0").Set("left_wheel_joint")
wheel_names.GetAttribute("inputs:input1").Set("right_wheel_joint")
base = stage.GetPrimAtPath("/World/iw_hub/chassis")
def matrix():
    return UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
origin = matrix().ExtractTranslation()
if os.environ.get("FACTORY_SPAWN"):
    desired=Gf.Vec3d(*json.loads(os.environ["FACTORY_SPAWN"]))
    body=UsdGeom.Xformable(stage.GetPrimAtPath("/World/iw_hub"))
    transform=body.GetLocalTransformation()
    transform.SetTranslateOnly(transform.ExtractTranslation()+desired-origin)
    body.MakeMatrixXform().Set(transform)
    origin=matrix().ExtractTranslation()
print("Origem do chassi",origin,"metros por unidade",UsdGeom.GetStageMetersPerUnit(stage),flush=True)
stage.GetPrimAtPath("/Environment").SetActive(False)
import cv2
import numpy as np
import asyncio
from omni.kit.viewport.utility import create_viewport_window, capture_viewport_to_file, get_active_viewport

catalog="https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.0/Isaac/Environments/Simple_Warehouse/"
maps={"Industrial":"warehouse_multiple_shelves.usd","Original":"warehouse.usd","Empilhadeiras":"warehouse_with_forklifts.usd"}
choice=os.environ.get("FACTORY_MAP","Industrial")
asset=catalog+maps[choice] if choice in maps else choice
stage.GetPrimAtPath("/FlatGrid").SetActive(False)
warehouse=UsdGeom.Xform.Define(stage,"/World/Warehouse")
warehouse.GetPrim().GetReferences().AddReference(asset)
if not warehouse.GetPrim().GetChildren():
    raise RuntimeError("Falha ao compor o ambiente: "+asset)
print("Ambiente",asset,flush=True)
fill=UsdLux.DomeLight.Define(stage,"/World/Demo/LuzAmbiente")
fill.CreateIntensityAttr(350)
fill.CreateColorAttr((.9,.94,1.))
key=UsdLux.DistantLight.Define(stage,"/World/Demo/LuzPrincipal")
key.CreateIntensityAttr(2100)
key.AddRotateXYZOp().Set((20,-25,0))
import carb
settings=carb.settings.get_settings()
settings.set("/rtx/directLighting/sampledLighting/enabled",False)
settings.set("/rtx/indirectDiffuse/enabled",False)
settings.set("/rtx/post/aa/op",3)
barriers = []
def box(name, x, y, z, size, color, solid=True):
    cube = UsdGeom.Cube.Define(stage, "/World/Demo/" + name)
    cube.CreateSizeAttr(1)
    pos = cube.AddTranslateOp()
    pos.Set((origin[0]+x, origin[1]+y, z))
    cube.AddScaleOp().Set(size)
    cube.CreateDisplayColorAttr([color])
    if solid:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        barriers.append((name,origin[0]+x,origin[1]+y,size[0]/2,size[1]/2,0.))
    return pos

dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
detector=cv2.aruco.ArucoDetector(dictionary)
def place_marker(marker_id,x,y):
    # One floor decal mesh with a white quiet zone and a standard 4x4 code.
    marker=cv2.aruco.generateImageMarker(dictionary,marker_id,6)
    pattern=np.pad(marker,1,constant_values=255)
    mesh=UsdGeom.Mesh.Define(stage,f"/World/InstalledMarkers/ID_{marker_id}")
    pts=[]
    shades=[]
    for row,col in np.ndindex(pattern.shape):
        u=origin[0]+x+(col-4)*.14
        v=origin[1]+y+(3-row)*.14
        z=origin[2]-.076+.025
        pts.extend([(u,v,z),(u+.14,v,z),(u+.14,v+.14,z),(u,v+.14,z)])
        shade=.96 if pattern[row,col] else .005
        shades.append((shade,shade,shade))
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr([4]*64)
    mesh.CreateFaceVertexIndicesAttr(list(range(256)))
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDisplayColorPrimvar("uniform").Set(shades)
reader=UsdGeom.Camera.Define(stage,str(base.GetPath())+"/CameraEtiquetas")
reader.AddTranslateOp().Set((1.1,0,2.2))
reader.CreateFocalLengthAttr(12)
reader.CreateHorizontalApertureAttr(30)
reader.CreateVerticalApertureAttr(30)
main_view=get_active_viewport()
sensor_window=create_viewport_window("Camera | ArUco",width=256,height=256,position_x=10,position_y=340,camera_path=reader.GetPath())
sensor_view=sensor_window.viewport_api
sensor_view.resolution=(512,512)
photo=None
# Project the full initial vehicle bounds onto the floor, then move that
# rectangle with the chassis. Intersection is a conservative collision check.
bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(),["default","render"])

world_range=bounds.ComputeWorldBound(stage.GetPrimAtPath("/World/iw_hub")).ComputeAlignedRange()
inverse=matrix().GetInverse()
corners=[inverse.Transform(Gf.Vec3d(x,y,origin[2])) for x in
         (world_range.GetMin()[0],world_range.GetMax()[0]) for y in
         (world_range.GetMin()[1],world_range.GetMax()[1])]
if os.environ.get("FACTORY_PLATFORM_ONLY") == "1":
    # Express the projected bounding rectangle in the same axes as wheel odometry.
    metres = UsdGeom.GetStageMetersPerUnit(stage)
    x_min = min(point[0] for point in corners) * metres
    x_max = max(point[0] for point in corners) * metres
    y_min = min(point[1] for point in corners) * metres
    y_max = max(point[1] for point in corners) * metres
    footprint = [[x_min, y_min], [x_max, y_min], [x_max, y_max], [x_min, y_max]]
    pending = run / "footprint.tmp"
    pending.write_text(json.dumps(footprint))
    pending.replace(run / "footprint.json")
    profile = run / "platform.tmp"
    profile.write_text("backend: sitl\nplatform: isaac_iw_hub\nfootprint_file: footprint.json\n")
    profile.replace(run / "platform.yaml")

def clearance(pose):
    points=[pose.Transform(v) for v in corners]
    axes=[(1.,0.),(0.,1.)]
    for direction in [(1,0,0),(0,1,0)]:
        v=pose.TransformDir(Gf.Vec3d(*direction))
        n=math.hypot(v[0],v[1])
        axes.append((v[0]/n,v[1]/n))
    nearest=float("inf")
    for name,x,y,hw,hh,theta in barriers:
        gaps=[]
        c,s=math.cos(theta),math.sin(theta)
        for u,v in axes+[(c,s),(-s,c)]:
            projections=[u*p[0]+v*p[1] for p in points]
            center_projection=u*x+v*y
            radius=abs(u*c+v*s)*hw+abs(-u*s+v*c)*hh
            gaps.append(max(center_projection-radius-max(projections),min(projections)-center_projection-radius))
        nearest=min(nearest,max(gaps))
    return nearest
minimum=float("inf")
last_sample=0
last_image=0
from omni.kit.viewport.utility import get_active_viewport
camera=UsdGeom.Camera.Define(stage,"/World/Demo/Vista")
camera.CreateFocalLengthAttr(23)
target=Gf.Vec3d(origin[0],origin[1],0)
# Low oblique perspective shows rack depth and stays below the roof.
eye = target + Gf.Vec3d(-.4,-1,4.8)
camera.CreateFocalLengthAttr(14)
view=camera.AddTransformOp()
view.Set(Gf.Matrix4d().SetLookAt(eye,target,Gf.Vec3d(0,0,1)).GetInverse())
main_view.camera_path=str(camera.GetPath())
# Rasterized direct lighting keeps the recording clean without DLSS reconstruction.
settings.set("/rtx/minimal/mode",3)
settings.set("/rtx/sceneDb/ambientLightColor",[1.,1.,1.])
settings.set("/rtx/sceneDb/ambientLightIntensity",.65)
settings.set("/rtx/rendermode","MinimalRendering")
product=stage.GetPrimAtPath(main_view.render_product_path)
if product:
    product.CreateAttribute("omni:rtx:rendermode",Sdf.ValueTypeNames.Token).Set("MinimalRendering")
import omni.ui as ui
panel=ui.Window("Entrega na fabrica",width=285,height=125)
with panel.frame:
    with ui.VStack(spacing=4):
        status=ui.Label("Levantamento | Camera e LiDAR ativos")
last = None
timeline = omni.timeline.get_timeline_interface()
timeline.play()
print("Cena pronta, simulacao em Play",flush=True)
while app.is_running():
    app.update()
    pose = matrix()
    cp=pose.ExtractTranslation()
    focus=Gf.Vec3d(cp[0],cp[1],cp[2]+.12)
    if (focus-target).GetLength()>.18:
        target=focus
        view.Set(Gf.Matrix4d().SetLookAt(focus+Gf.Vec3d(-.5,-1.4,4.8),focus,Gf.Vec3d(0,0,1)).GetInverse())
    frame_file=run/"camera-atual.png"
    if photo is not None and photo.done():
        photo.result()
        photo=None
        gray=cv2.imread(str(frame_file),cv2.IMREAD_GRAYSCALE)
        if gray is not None:
            if not (run/"camera-inicial.png").exists():
                cv2.imwrite(str(run/"camera-inicial.png"),gray)
            quads,ids,_=detector.detectMarkers(gray)
            detections=[]
            for quad,idx in zip(quads,ids.flatten() if ids is not None else []):
                u,v=quad.reshape(4,2).mean(axis=0)
                corners_px=quad.reshape(4,2)
                side_px=np.linalg.norm(corners_px-np.roll(corners_px,1,axis=0),axis=1).mean()
                scale=.84/float(side_px)
                height,width=gray.shape
                detections.append([int(idx),1.1+(float(u)-(width-1)/2)*scale,((height-1)/2-float(v))*scale])
                sample=run/("aruco-"+str(idx)+".png")
                if not sample.exists():
                    cv2.imwrite(str(sample),gray)
            tmp=run/"camera.tmp"
            tmp.write_text(json.dumps(dict(stamp=image_time,detections=detections)))
            try:
                tmp.replace(run/"camera.json")
            except PermissionError:
                pass  # Windows reader is using the last complete frame.
    if photo is None and time.monotonic()-last_image>.4:
        last_image=time.monotonic()
        image_time=timeline.get_current_time()
        capture=capture_viewport_to_file(sensor_view,str(frame_file))
        photo=asyncio.ensure_future(capture.wait_for_result())
    minimum=min(minimum,clearance(pose))
    if time.monotonic()-last_sample>.25:
        last_sample=time.monotonic()
        with (run/"trajetoria.jsonl").open("a") as trace:
            trace.write(json.dumps(dict(chassis=list(pose.ExtractTranslation()),folga_min_m=minimum if math.isfinite(minimum) else None))+"\n")
    request = run / "request.json"
    if not request.exists():
        continue
    cmd = json.loads(request.read_text())
    if cmd["id"] == last:
        continue
    last = cmd["id"]
    op = cmd["op"]
    current = pose.ExtractTranslation()
    ok = True
    if op == "block":
        status.text="Corredor bloqueado | Replanejamento"
        dx,dy,relative_heading=cmd["placement"]
        location=pose.Transform(Gf.Vec3d(dx,dy,0))
        axis=pose.TransformDir(Gf.Vec3d(1,0,0))
        angle=math.atan2(axis[1],axis[0])+relative_heading
        barrier=box("Bloqueio",location[0]-origin[0],location[1]-origin[1],location[2]-.076+.55,(1,2.9,1.1),(.96,.32,.035))
        geom=UsdGeom.Xformable(barrier.GetAttr().GetPrim())
        translate,scale=geom.GetOrderedXformOps()
        rotate=geom.AddRotateZOp()
        rotate.Set(math.degrees(angle))
        geom.SetXformOpOrder([translate,rotate,scale])
        barriers[-1]=(*barriers[-1][:-1],angle)
    elif op=="install":
        marker=int(cmd["station"])
        ok=0<=marker<50 and not stage.GetPrimAtPath(f"/World/InstalledMarkers/ID_{marker}")
        if ok:
            location=pose.Transform(Gf.Vec3d(1.5,0,0))
            place_marker(marker,location[0]-origin[0],location[1]-origin[1])
    elif op=="reset_block":
        if barriers:
            stage.RemovePrim("/World/Demo/Bloqueio")
            barriers.clear()
        minimum=float("inf")
    else:
        ok=False
    tmp = run / "reply.tmp"
    tmp.write_text(json.dumps(dict(id=last, ok=ok, folga_min_m=minimum if math.isfinite(minimum) else None)))
    tmp.replace(run / "reply.json")
app.close()

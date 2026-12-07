import heapq
import json
import math
import os
import time
from pathlib import Path as File

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException

run = File(os.environ["FACTORY_RUN"])
import builtins
def print(*args, **kwargs):
    builtins.print(*args, **kwargs)
    with (run/"mission.log").open("a") as log:
        builtins.print(*args, file=log)
rclpy.init()
node = Node("factory_navigation")
tf = Buffer()
listener = TransformListener(tf, node)
grid = scan = odom = None
def on_odom(msg):
    global odom
    odom = msg
node.create_subscription(Odometry,"/odom",on_odom,qos_profile_sensor_data)
def on_grid(msg):
    global grid
    grid = msg
def on_scan(msg):
    global scan
    scan = msg
node.create_subscription(OccupancyGrid, "/map", on_grid, qos_profile_sensor_data)
node.create_subscription(LaserScan,"/scan_front",on_scan,qos_profile_sensor_data)
vel = node.create_publisher(Twist,"/cmd_vel",1)
plan_pub = node.create_publisher(Path,"/plan",1)
trail_pub = node.create_publisher(Path,"/trail",1)
goal_pub = node.create_publisher(PoseStamped,"/goal_pose",1)
trail = Path()
def tick():
    rclpy.spin_once(node,timeout_sec=.03)
def command(v=0.,w=0.):
    m=Twist()
    m.linear.x=float(v)
    m.angular.z=float(w)
    vel.publish(m)
def pose(child):
    t=tf.lookup_transform("map",child,Time.from_msg(scan.header.stamp)).transform
    q=t.rotation
    return t.translation.x,t.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def point(x,y):
    m=PoseStamped()
    m.header.frame_id="map"
    m.header.stamp=node.get_clock().now().to_msg()
    m.pose.position.x=float(x)
    m.pose.position.y=float(y)
    m.pose.orientation.w=1.
    return m
observations={}
last_sighting={}
def at_marker(station):
    if station not in last_sighting:
        return False
    stamp,distance,_=last_sighting[station]
    age=node.get_clock().now().nanoseconds/1e9-stamp
    return 0<=age<.45 and distance<.48
def state():
    deadline=time.monotonic()+(360 if scan is None else 30)
    report=time.monotonic()+10
    while time.monotonic()<deadline:
        tick()
        if time.monotonic()>report:
            print("Sinais",grid is not None,scan is not None,node.get_clock().now().nanoseconds,locals().get("last_tf_error"),flush=True)
            report=time.monotonic()+10
        if grid and scan and any(math.isfinite(v) for v in scan.ranges):
            try:
                sensor=pose("lidar_front")
                robot=pose("chassis")
                if abs(node.get_clock().now().nanoseconds-Time.from_msg(scan.header.stamp).nanoseconds)<1e9:
                    capture=run/"camera.json"
                    if capture.exists():
                        try:
                            frame=json.loads(capture.read_text())
                        except (PermissionError,FileNotFoundError):
                            return robot,sensor
                        stamp=node.get_clock().now().nanoseconds/1e9
                        if abs(stamp-frame["stamp"])<.65 and frame["detections"]:
                            try:
                                t=tf.lookup_transform("map","chassis",Time(nanoseconds=int(frame["stamp"]*1e9))).transform
                            except TransformException:
                                return robot,sensor
                            q=t.rotation
                            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                            for idx,dx,dy in frame["detections"]:
                                name=int(idx)
                                estimate=(t.translation.x+dx*math.cos(yaw)-dy*math.sin(yaw),
                                          t.translation.y+dx*math.sin(yaw)+dy*math.cos(yaw))
                                last_sighting[name]=(frame["stamp"],math.hypot(dx,dy),estimate)
                                if name not in observations:
                                    print("ArUco detectado:",name,flush=True)
                                samples=observations.setdefault(name,[])
                                if not samples or math.dist(samples[-1],estimate)>.01:
                                    samples.append(estimate)
                    return robot,sensor
            except TransformException as exc:
                last_tf_error=str(exc)
        command()
    raise RuntimeError(f"Prontidao: mapa={grid is not None}, scan={scan is not None}, TF={locals().get('last_tf_error')}, clock={node.get_clock().now().nanoseconds}")
def drive(target, planned=False, station=None):
    report=time.monotonic()+5
    previous_pose=None
    last_progress=time.monotonic()
    deadline=last_progress+160
    while time.monotonic()<deadline:
        (x,y,a),_=state()
        if at_marker(station):
            command()
            return
        if previous_pose is None or math.dist(previous_pose[:2],(x,y))>.06 or abs(math.remainder(a-previous_pose[2],2*math.pi))>.12:
            previous_pose=(x,y,a)
            last_progress=time.monotonic()
        elif time.monotonic()-last_progress>12:
            command()
            if planned:
                return False
            raise RuntimeError("Sem progresso no deslocamento")
        dx,dy=target[0]-x,target[1]-y
        if math.hypot(dx,dy)<(.25 if planned else .2):
            command()
            return
        if time.monotonic()>report:
            print("Pose de controle",round(x,2),round(y,2),round(a,2),flush=True)
            report=time.monotonic()+10
        err=math.remainder(math.atan2(dy,dx)-a,2*math.pi)
        front=[v for i,v in enumerate(scan.ranges) if abs(scan.angle_min+i*scan.angle_increment)<.45 and v>scan.range_min]
        if abs(err)<.35 and min(front,default=99)<.65:
            print("Obstaculo",target,(x,y,a),np.percentile(front,[0,10,25,50,90,100]),scan.range_min,flush=True)
            (run/"scan-stop.json").write_text(json.dumps(dict(min_angle=scan.angle_min,increment=scan.angle_increment,ranges=list(scan.ranges))))
            command()
            if planned:
                return False
            raise RuntimeError("Cobertura interrompida por obstaculo")
        command(.5 if abs(err)<.35 else 0.,np.clip(1.8*err,-1,1))
        if not trail.poses or math.hypot(x-trail.poses[-1].pose.position.x,y-trail.poses[-1].pose.position.y)>.12:
            trail.header=point(x,y).header
            trail.poses.append(point(x,y))
            trail_pub.publish(trail)
    raise RuntimeError("Tempo excedido no deslocamento")
def protocol(op,station="",placement=None,object_name=""):
    ident=time.time_ns()
    tmp=run/"request.tmp"
    tmp.write_text(json.dumps(dict(id=ident,op=op,station=station,placement=placement,object=object_name)))
    tmp.replace(run/"request.json")
    end=time.monotonic()+20
    while time.monotonic()<end:
        tick()
        if (run/"reply.json").exists():
            ans=json.loads((run/"reply.json").read_text())
            if ans["id"]==ident:
                if not ans["ok"]:
                    raise RuntimeError(str(ans))
                print(op,ans,flush=True)
                return
    raise RuntimeError("Isaac sem resposta para "+op)
def route(start,goal,sensor,avoid=()):
    info=grid.info
    res=info.resolution
    ox,oy=info.origin.position.x,info.origin.position.y
    def cell(x,y):
        return math.floor((y-oy)/res),math.floor((x-ox)/res)
    occ=np.array(grid.data).reshape(info.height,info.width)
    blocked=occ!=0
    for i,v in enumerate(scan.ranges):
        if scan.range_min<v<scan.range_max:
            angle=sensor[2]+scan.angle_min+i*scan.angle_increment
            r,c=cell(sensor[0]+v*math.cos(angle),sensor[1]+v*math.sin(angle))
            if 0<=r<info.height and 0<=c<info.width:
                blocked[r,c]=True
    clearance=cv2.distanceTransform(np.pad((~blocked).astype(np.uint8),1),cv2.DIST_L2,5)[1:-1,1:-1]*res
    for x,y in avoid:
        r,c=cell(x,y)
        cv2.circle(clearance,(c,r),max(1,round(.23/res)),0.,-1)
    free=clearance>.65
    margin=np.maximum(0.,1.05-clearance)*7
    start,goal=cell(*start),cell(*goal)
    if not (0<=goal[0]<info.height and 0<=goal[1]<info.width):
        raise RuntimeError("A* sem rota livre ate a estacao")
    # The docking zone is wider than one map pixel.
    if not free[goal]:
        rows,cols=np.where(free)
        dist=(rows-goal[0])**2+(cols-goal[1])**2
        if not len(dist) or dist.min()>(.23/res)**2:
            raise RuntimeError("A* sem rota livre ate a estacao")
        idx=np.argmin(dist)
        goal=int(rows[idx]),int(cols[idx])
    queue=[(0,0,start)]
    parent={start:None}
    cost={start:0}
    while queue:
        _,g,p=heapq.heappop(queue)
        if g!=cost[p]:
            continue
        if p==goal:
            path=[]
            while p is not None:
                path.append((ox+(p[1]+.5)*res,oy+(p[0]+.5)*res))
                p=parent[p]
            return path[::-1]
        for dr,dc in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,-1),(1,-1),(-1,1)):
            n=p[0]+dr,p[1]+dc
            if not (0<=n[0]<info.height and 0<=n[1]<info.width):
                continue
            if not free[n] and not (clearance[n]>.42 and clearance[n]>=clearance[p] and not free[p]):
                continue
            ng=g+math.hypot(dr,dc)*(1+margin[n])
            if ng<cost.get(n,math.inf):
                cost[n]=ng
                parent[n]=p
                heapq.heappush(queue,(ng+math.dist(n,goal),ng,n))
    raise RuntimeError("A* sem rota livre ate a estacao")
def navigate(goal,block=False,station=None):
    avoid=[]
    end=time.monotonic()+600
    inserted=False
    rerouted=False
    detected=False
    while time.monotonic()<end:
        robot,sensor=state()
        if station in last_sighting:
            stamp,distance,estimate=last_sighting[station]
            if distance<2. and 0<=node.get_clock().now().nanoseconds/1e9-stamp<.6:
                goal=estimate
        if math.dist(robot[:2],goal)<(.30 if station else .45) or at_marker(station):
            if inserted:
                print("Bloqueio observado:",detected,"desvio registrado:",rerouted)
            command()
            return
        path=route(robot[:2],goal,sensor,avoid)
        msg=Path()
        msg.poses=[point(*p) for p in path]
        msg.header=msg.poses[0].header
        plan_pub.publish(msg)
        goal_pub.publish(point(*goal))
        if block and not inserted and len(path)*grid.info.resolution>4.:
            (run/"plano-inicial.json").write_text(json.dumps(path))
            visible_until=time.monotonic()+2
            while time.monotonic()<visible_until:
                tick()
            mid=len(path)//2
            crossing=path[mid]
            ahead=path[min(mid+8,len(path)-1)]
            behind=path[max(0,mid-8)]
            heading=math.atan2(ahead[1]-behind[1],ahead[0]-behind[0])
            c,s=math.cos(heading),math.sin(heading)
            def local(p):
                dx,dy=p[0]-crossing[0],p[1]-crossing[1]
                return dx*c+dy*s,-dx*s+dy*c
            # Express the test fixture in the stopped vehicle's frame.
            robot,_=state()
            dx,dy=crossing[0]-robot[0],crossing[1]-robot[1]
            a=robot[2]
            protocol("block",placement=[dx*math.cos(a)+dy*math.sin(a),
                                        -dx*math.sin(a)+dy*math.cos(a),heading-a])
            inserted=True
            continue
        if inserted:
            for i,v in enumerate(scan.ranges):
                if scan.range_min<v<scan.range_max:
                    a=sensor[2]+scan.angle_min+i*scan.angle_increment
                    px=sensor[0]+v*math.cos(a)
                    py=sensor[1]+v*math.sin(a)
                    along,across=local((px,py))
                    if abs(along)<.65 and abs(across)<1.55:
                        if not detected:
                            print("Bloqueio detectado no laser",round(px,2),round(py,2),flush=True)
                        detected=True
                        break
            if detected and not rerouted and local(robot)[0]<-.55:
                alternate=min(path,key=lambda p:abs(local(p)[0]))
                if abs(local(alternate)[1])>1.55:
                    (run/"plano-alternativo.json").write_text(json.dumps(path))
                    print("Travessia do corredor, antes/depois",crossing,alternate,flush=True)
                    rerouted=True
            with (run/"planos-apos.jsonl").open("a") as log:
                log.write(json.dumps(path)+"\n")
        target=next((p for p in path if math.dist(robot[:2],p)>.5),path[-1])
        if drive(target,True,station) is False:
            avoid.append(target)
            print("Replanejando a aproximacao",target,flush=True)
            if len(avoid)>=6:
                raise RuntimeError("Sem progresso no deslocamento")
    raise RuntimeError("Tempo excedido na navegacao")

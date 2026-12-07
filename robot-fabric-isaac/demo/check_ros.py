import os
import time
import argparse
from pathlib import Path
parser = argparse.ArgumentParser()
parser.add_argument("--run", type=Path)
args = parser.parse_args()
runs = Path(__file__).resolve().parents[1] / "runs"
directory = args.run or max(runs.iterdir(), key=lambda p:p.name)
endpoint = (directory/"zenoh-endpoint.txt").read_text().strip()
os.environ["ZENOH_CONFIG_OVERRIDE"] = f'connect/endpoints=["{endpoint}"];scouting/multicast/enabled=false'
os.environ["ROS_DOMAIN_ID"]="41"
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from collections import Counter
rclpy.init()
n=Node("demo_diagnostic")
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile,DurabilityPolicy
sources=set()
def tf_source(msg,info):
    for t in msg.transforms:
        if t.child_frame_id=="lidar_front":
            sources.add((t.header.frame_id,str(getattr(info,"publisher_gid",info))))
n.create_subscription(TFMessage,"/tf_static",tf_source,QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(TFMessage,"/tf",tf_source,qos_profile_sensor_data)
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
buf=Buffer()
listener=TransformListener(buf,n)
counts=Counter()
def cb(topic,msg):
    global stamp
    if topic=="/scan_front": stamp=Time.from_msg(msg.header.stamp)
    counts[topic]+=1
    if counts[topic]==1:
        print(topic,str(msg)[:280],flush=True)
for topic,type_ in [("/clock",Clock),("/scan_front",LaserScan),("/odom",Odometry),("/map",OccupancyGrid)]:
    n.create_subscription(type_,topic,lambda msg,t=topic:cb(t,msg),qos_profile_sensor_data)
end=time.monotonic()+12
while time.monotonic()<end:
    rclpy.spin_once(n,timeout_sec=.1)
print(n.get_topic_names_and_types(),counts,flush=True)
print("Publicadores /tf_static",[(p.node_name,list(p.endpoint_gid)) for p in n.get_publishers_info_by_topic("/tf_static")],flush=True)
print("Fontes lidar",sources,flush=True)
print(buf.all_frames_as_yaml(),flush=True)
for a,b in [("map","odom"),("odom","chassis"),("chassis","lidar_front")]:
    try:
        print(a,b,buf.lookup_transform(a,b,stamp))
    except Exception as e:
        print(a,b,str(e))
rclpy.shutdown()





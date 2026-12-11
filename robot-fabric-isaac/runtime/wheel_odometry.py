import json
import math
import os
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


class WheelOdometry(Node):
    def __init__(self):
        super().__init__("wheel_odometry")
        self.calibration = Path(os.environ["FACTORY_RUN"]) / "wheel-calibration.json"
        self.base_frame = "base_link" if os.environ.get("FACTORY_PLATFORM_ONLY") == "1" else "chassis"
        self.geometry = None
        self.previous = None
        self.x = self.y = self.yaw = 0.
        self.publisher = self.create_publisher(Odometry, "/odom", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(JointState, "/wheel_states", self.update, qos_profile_sensor_data)

    def update(self, msg):
        if self.geometry is None:
            if not self.calibration.exists():
                return
            self.geometry = json.loads(self.calibration.read_text())
        left = msg.name.index("left_wheel_joint")
        right = msg.name.index("right_wheel_joint")
        stamp = msg.header.stamp
        now = stamp.sec + stamp.nanosec*1e-9
        if self.previous is None:
            print("Primeira leitura das rodas",msg.name,now,flush=True)
            self.previous = now
        dt = now-self.previous
        if dt < 0:
            raise RuntimeError("Relogio dos encoders voltou no tempo")
        self.previous = now
        radius = self.geometry["radius"]
        speed = radius*(msg.velocity[right]+msg.velocity[left])/2
        turn = radius*(msg.velocity[right]-msg.velocity[left])/self.geometry["track"]
        mid = self.yaw+turn*dt/2
        self.x += speed*dt*math.cos(mid)
        self.y += speed*dt*math.sin(mid)
        self.yaw += turn*dt
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = self.base_frame
        pose = odom.pose.pose
        pose.position.x,pose.position.y = self.x,self.y
        pose.orientation.z,pose.orientation.w = math.sin(self.yaw/2),math.cos(self.yaw/2)
        odom.twist.twist.linear.x,odom.twist.twist.angular.z = speed,turn
        self.publisher.publish(odom)
        transform = TransformStamped()
        transform.header,transform.child_frame_id = odom.header,odom.child_frame_id
        transform.transform.translation.x,transform.transform.translation.y = self.x,self.y
        transform.transform.rotation = pose.orientation
        self.tf.sendTransform(transform)


if __name__ == "__main__":
    rclpy.init()
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

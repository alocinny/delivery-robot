from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    params = Path(__file__).with_name("iw_hub_slam.yaml")
    slam = Path(get_package_share_directory("slam_toolbox")) / "launch/online_async_launch.py"
    return LaunchDescription([
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="chassis_lidar_front", arguments=[
                 "--x", "0.283198", "--y", "0.018104", "--z", "0.180890",
                 "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
                 "--frame-id", "chassis", "--child-frame-id", "lidar_front"],
             parameters=[{"use_sim_time": True}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam)),
                                 launch_arguments={"slam_params_file": str(params),
                                                   "use_sim_time": "true"}.items()),
    ])

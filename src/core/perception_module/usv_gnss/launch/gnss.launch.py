# 单独启动实船 GNSS 定位节点；命名空间须与感知、决策、航控一致，参数文件默认用本包 config/gnss.yaml。
"""Start the GNSS odometry node."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 声明命名空间与参数文件两个启动参数，并启动节点。
def generate_launch_description():
    default_params = os.path.join(get_package_share_directory("usv_gnss"), "config", "gnss.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("robot_namespace", default_value="otter",
                              description="Vessel namespace shared with perception/decision/control, e.g. otter"),
        DeclareLaunchArgument("gnss_params", default_value=default_params,
                              description="ROS parameter file for the GNSS odometry node"),
        Node(package="usv_gnss", executable="gnss_odometry_node", name="gnss_odometry",
             namespace=LaunchConfiguration("robot_namespace"), output="screen",
             parameters=[LaunchConfiguration("gnss_params")]),
    ])

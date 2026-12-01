# 单独启动电量监控节点；命名空间须与决策一致，参数文件默认用本包 config/battery.yaml。
"""Start the battery monitor node."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 声明命名空间与参数文件两个启动参数，并启动节点。
def generate_launch_description():
    default_params = os.path.join(get_package_share_directory("usv_battery"), "config", "battery.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("robot_namespace", default_value="otter",
                              description="Namespace of the navigation nodes, e.g. otter"),
        DeclareLaunchArgument("battery_params", default_value=default_params,
                              description="ROS parameter file for the battery node"),
        Node(package="usv_battery", executable="battery_node", name="battery",
             namespace=LaunchConfiguration("robot_namespace"), output="screen",
             parameters=[LaunchConfiguration("battery_params")]),
    ])

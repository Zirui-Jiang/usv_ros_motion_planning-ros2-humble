# 单独启动实船 PCA9685 电调输出节点；命名空间须与航控一致，参数文件默认用本包 config/thruster_pwm.yaml。
"""Start the PCA9685 thruster output node."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 声明命名空间与参数文件两个启动参数，并启动节点。
def generate_launch_description():
    default_params = os.path.join(get_package_share_directory("usv_thruster_pwm"), "config", "thruster_pwm.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("robot_namespace", default_value="otter",
                              description="Namespace of usv_control, e.g. otter"),
        DeclareLaunchArgument("thruster_pwm_params", default_value=default_params,
                              description="ROS parameter file for the PWM output node"),
        Node(package="usv_thruster_pwm", executable="thruster_pwm_node", name="thruster_pwm",
             namespace=LaunchConfiguration("robot_namespace"), output="screen",
             parameters=[LaunchConfiguration("thruster_pwm_params")]),
    ])

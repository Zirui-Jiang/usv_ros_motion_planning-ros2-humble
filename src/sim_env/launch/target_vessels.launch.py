#!/usr/bin/env python3
# 仿真目标船入口：在本船命名空间下按场景文件生成并移动目标船，发布真值目标列表；仿真已由 main.launch.py 启动。
"""Start simulated target vessels for collision-avoidance tests."""
import os


# 场景默认取安装区 config/targets/head_on.yaml；本船起步（实测航速达到 autostart_speed）时目标开始运动。
def generate_launch_description():
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue
    share = get_package_share_directory("sim_env")
    arguments = [
        DeclareLaunchArgument("scenario", default_value=os.path.join(share, "config", "targets", "head_on.yaml"),
                              description="Target scenario YAML (see config/targets/README.md)"),
        DeclareLaunchArgument("robot_namespace", default_value="otter"),
        DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("autostart_speed", default_value="0.3",
                              description="Start when own speed reaches this (m/s); 0 = at once, <0 = wait for targets/start"),
        DeclareLaunchArgument("detection_range", default_value="300.0",
                              description="Publish only targets within this range of the own vessel (m); 0 = all"),
        DeclareLaunchArgument("spawn_models", default_value="true", choices=["true", "false"]),
    ]
    node = Node(
        package="sim_env", executable="target_vessels", name="target_vessels",
        namespace=LaunchConfiguration("robot_namespace"), output="screen",
        parameters=[{
            "scenario_file": LaunchConfiguration("scenario"),
            "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
            "autostart_speed": ParameterValue(LaunchConfiguration("autostart_speed"), value_type=float),
            "detection_range": ParameterValue(LaunchConfiguration("detection_range"), value_type=float),
            "spawn_models": ParameterValue(LaunchConfiguration("spawn_models"), value_type=bool),
        }])
    return LaunchDescription(arguments + [node])

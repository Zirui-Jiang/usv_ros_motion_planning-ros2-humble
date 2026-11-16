"""Run the LaDDS bridge and 0211 route adapter."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('usv_ladds_bridge'))
    parameters = LaunchConfiguration('params_file')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'route.yaml')),
        DeclareLaunchArgument('backend', default_value='tcp'),
        DeclareLaunchArgument('relay_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('relay_port', default_value='17880'),
        DeclareLaunchArgument('obstacle_input_topic', default_value='/ladds/obstacle_in'),
        DeclareLaunchArgument('obstacle_send_topic', default_value='0141'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'bridge.launch.py')),
            launch_arguments={name: LaunchConfiguration(name) for name in
                              ('params_file', 'backend', 'relay_host', 'relay_port',
                               'obstacle_input_topic', 'obstacle_send_topic',
                               'use_sim_time')}.items()),
        # CCS 平台的四条报文（OSJET 由航控桨角、转速换算；COLTYP、OSBHV、OSCA 要决策有避碰才有）。
        Node(package='usv_ladds_bridge', executable='usv_ladds_ccs_node', output='screen',
             parameters=[parameters, {'use_sim_time': ParameterValue(
                 LaunchConfiguration('use_sim_time'), value_type=bool)}]),
        # 0141 → 决策的目标列表（只供 0221 目标跟踪用的一路，见 route.yaml 的 usv_ladds_targets）。
        Node(package='usv_ladds_bridge', executable='usv_ladds_targets_node', name='usv_ladds_targets',
             output='screen',
             parameters=[parameters, {'use_sim_time': ParameterValue(
                 LaunchConfiguration('use_sim_time'), value_type=bool)}]),
        # 探测到的目标 → 0141 上行（联调目标跟踪时让前端看到仿真目标）。
        Node(package='usv_ladds_bridge', executable='usv_ladds_target_report_node',
             name='usv_ladds_target_report', output='screen',
             parameters=[parameters, {'use_sim_time': ParameterValue(
                 LaunchConfiguration('use_sim_time'), value_type=bool)}]),
        Node(package='usv_ladds_bridge', executable='usv_ladds_route_node',
             output='screen',
             parameters=[parameters, {'use_sim_time': ParameterValue(
                 LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])

# CCS 测试平台联调入口：感知、决策和 CCS 适配节点，state_source 为 dds 时再加 LaDDS 桥、0211 航路适配器和
# 0141 → 动态避碰目标列表（usv_ladds_targets）；
# 不起仿真，也不起航控。导航、代价地图和 LaDDS 参数路径由 scripts/start_ccs.bash 给出。
"""Perception, decision and the CCS adapter, without Gazebo or usv_control.

The platform simulates the vessel; the adapter steers it with waterjet
($OSJET) power and azimuth orders, so the thrust controller is not started. With
state_source:=dds (default) the own ship, targets and route arrive from the
back end as LaDDS 0411/0141/0211, so the LaDDS bridge and route adapter
(usv_ladds_bridge route.launch.py) run too. Start it through
scripts/start_ccs.bash, which prepares the YAML files. Launch arguments share
one context, so the included entries read the same robot_type, config paths
and clock setting.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.conditions import LaunchConfigurationEquals
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# 按包名定位已安装的 launch 文件并原样包含。
def _include(package, launch_file, **kwargs):
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), **kwargs)


# 先声明时钟和 0141 障碍层的默认值（墙钟、打开），再包含感知与决策；适配节点退出时整组停止。
def generate_launch_description():
    share = get_package_share_directory("usv_ccs_bridge")
    bridge = Node(
        package="usv_ccs_bridge", executable="ccs_bridge_node", name="ccs_bridge", output="screen",
        # robot_namespace is declared by the included navigation entries and defaults to robot_type.
        namespace=LaunchConfiguration("robot_namespace"),
        parameters=[LaunchConfiguration("bridge_params"), {
            "host": LaunchConfiguration("host"),
            "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
            "state_source": LaunchConfiguration("state_source"),
            "safe_distance_nm": ParameterValue(LaunchConfiguration("safe_distance_nm"), value_type=float),
        }])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
        # 目标船画成的栅格走感知现成的 0141 障碍层（话题 /<命名空间>/ladds/obstacle_grid）。
        DeclareLaunchArgument("ladds_obstacles", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("state_source", default_value="dds", choices=["dds", "platform"],
                              description="dds: vessel, targets and route as LaDDS 0411/0141/0211 from the back end; "
                                          "platform: from the platform's own messages (stand-in tests)"),
        DeclareLaunchArgument("host", default_value="127.0.0.1", description="CCS platform address"),
        DeclareLaunchArgument("port", default_value="13145", description="CCS platform port (fixed by the protocol)"),
        DeclareLaunchArgument("bridge_params", default_value=os.path.join(share, "config", "ccs_bridge.yaml")),
        # state_source:=dds 时的 LaDDS 桥参数（已换成本船命名空间）与中继地址。
        DeclareLaunchArgument("ladds_params", default_value="",
                              description="usv_ladds_bridge route parameters for this vessel (dds only)"),
        DeclareLaunchArgument("backend", default_value="tcp", choices=["tcp", "native"]),
        DeclareLaunchArgument("relay_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("relay_port", default_value="17880"),
        # dds 时 0141 目标另经 usv_ladds_targets 转成动态避碰的目标列表；原点必须与 usv_ladds_rx 解 0411 的原点相同。
        DeclareLaunchArgument("targets_origin_latitude", default_value="39.9450901"),
        DeclareLaunchArgument("targets_origin_longitude", default_value="116.3342309"),
        DeclareLaunchArgument("targets_default_radius", default_value="30.0"),
        # 避碰用的安全会遇距离（海里）：0 为不下发、决策沿用启动配置（适配节点自己握手时则按每个场景的
        # @SCINFO 预设值 × safe_distance_factor 自动下发）。
        DeclareLaunchArgument("safe_distance_nm", default_value="0.0"),
        _include("usv_perception", "perception.launch.py"),
        _include("usv_decision", "decision.launch.py"),
        bridge,
        RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=[Shutdown(reason="CCS bridge exited")])),
        _include("usv_ladds_bridge", "route.launch.py",
                 condition=LaunchConfigurationEquals("state_source", "dds"),
                 launch_arguments={"params_file": LaunchConfiguration("ladds_params"),
                                   "backend": LaunchConfiguration("backend"),
                                   "relay_host": LaunchConfiguration("relay_host"),
                                   "relay_port": LaunchConfiguration("relay_port"),
                                   "use_sim_time": LaunchConfiguration("use_sim_time")}.items()),
        _include("usv_ladds_bridge", "targets.launch.py",
                 condition=LaunchConfigurationEquals("state_source", "dds"),
                 launch_arguments={"robot_namespace": LaunchConfiguration("robot_namespace"),
                                   "origin_latitude": LaunchConfiguration("targets_origin_latitude"),
                                   "origin_longitude": LaunchConfiguration("targets_origin_longitude"),
                                   "default_radius": LaunchConfiguration("targets_default_radius"),
                                   "use_sim_time": LaunchConfiguration("use_sim_time")}.items()),
    ])

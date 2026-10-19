# 组合 Gazebo 仿真支撑和感知、决策、航控入口，并统一传递命名空间、时钟及配置路径。
"""Simulation composition and forwarding entries for ordinary navigation."""
from dataclasses import dataclass
import os
import re
import sys
import tempfile

from usv_navigation.launch_support import (
    ALGORITHM_CONFIGS, NAVIGATION_ARGUMENT_NAMES,
    navigation_arguments, navigation_settings, robot_config_default,
)
from usv_navigation import launch_support as navigation_launch
from sim_env.wind_profiles import xacro_wind_arguments


# 代价地图默认随船型选择（{robot} 换成 robot_type），建图配置与船型无关。
PERCEPTION_CONFIGS = (
    ("mapping_config", ("costmap", "mapping.yaml")),
    ("costmap_config", ("robots", "{robot}", "global_costmap_params_{robot}.yaml")),
)
# 展开 xacro 时的固定参数：定位取仿真真值，故关闭 IMU/GPS 并启用 LiDAR。
XACRO_ARGUMENTS = " imu_enabled:=false gps_enabled:=false lidar_enabled:=true"
# WAM-V 的推进器布局跟随船模 YAML 的推进形式，仿真船模与导航侧模型才一致：
# 两台艉推（H）用于固定桨差动和全回转，T 型另带一台横置的独立侧推器。
WAMV_THRUSTER_LAYOUTS = {"Differential": "H", "Azimuth": "H", "Omni": "T"}
COMMON_ARGUMENT_NAMES = (
    "world", "robot_x", "robot_y", "robot_z", "robot_yaw", "gui", "rviz", "headless",
    *NAVIGATION_ARGUMENT_NAMES, *[name for name, _ in PERCEPTION_CONFIGS],
)
MODULE_ENTRIES = {
    "simulation_support": "sim_env",
    "perception": "usv_perception",
    "decision": "usv_decision",
    "control": "usv_control",
}


# 读取可选的用户场景配置；world 与船型（robot1_type）取自同一份文件，文件不存在时使用默认启动参数。
def load_user_config():
    """Return the optional user_config.yaml mapping located by usv_navigation."""
    return navigation_launch.load_user_config()[1]


# 出生位姿默认取用户场景配置 robots_config 里 robot1 的 x/y/z_pos（米）和 yaw（弧度）；没写的项用 ocean 的默认出生点。
def user_spawn_pose(values):
    """Default spawn pose from robot1_x_pos/robot1_y_pos/robot1_z_pos/robot1_yaw of user_config.yaml."""
    pose = {"robot_x": "23.0", "robot_y": "-10.0", "robot_z": "0.0", "robot_yaw": "0.0"}
    keys = {"robot_x": "robot1_x_pos", "robot_y": "robot1_y_pos", "robot_z": "robot1_z_pos", "robot_yaw": "robot1_yaw"}
    for entry in values.get("robots_config") or []:
        if isinstance(entry, dict) and "robot1_type" in entry:
            for name, key in keys.items():
                if entry.get(key) not in (None, ""):
                    pose[name] = str(float(entry[key]))
            break
    return pose


# 声明各入口共用的参数，感知配置默认值来自感知包自己的安装资源。
def common_arguments():
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import DeclareLaunchArgument
    perception_share = get_package_share_directory("usv_perception")
    user_config = load_user_config()
    spawn = user_spawn_pose(user_config)
    arguments = [
        DeclareLaunchArgument("world", default_value=str(user_config.get("world", "ocean"))),
        DeclareLaunchArgument("robot_x", default_value=spawn["robot_x"]),
        DeclareLaunchArgument("robot_y", default_value=spawn["robot_y"]),
        DeclareLaunchArgument("robot_z", default_value=spawn["robot_z"]),
        DeclareLaunchArgument("robot_yaw", default_value=spawn["robot_yaw"]),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"],
                              description="Start the Gazebo client"),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"],
                              description="Start RViz"),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"],
                              description="Disable both Gazebo GUI and RViz"),
        DeclareLaunchArgument(
            "localization_odom_topic",
            default_value="odom",
            description="Relative topic name used by fake_localization for ground-truth odometry.",
        ),
        *navigation_arguments(),
    ]
    for name, relative in PERCEPTION_CONFIGS:
        arguments.append(DeclareLaunchArgument(
            name, default_value=robot_config_default(perception_share, relative)))
    return arguments


# 在实际 launch 上下文中求值，不能把 LaunchConfiguration 对象直接当作参数字符串。
def _value(context, name):
    from launch.substitutions import LaunchConfiguration
    return LaunchConfiguration(name).perform(context)


# 严格接受 true/false，避免非空字符串 false 被 Python 当成真。
def _boolean(context, name):
    value = _value(context, name).lower()
    if value not in ("true", "false"):
        raise ValueError(f"{name} must be true or false")
    return value == "true"


# 保存已解析的仿真资源路径、命名空间、时钟和初始位姿，供组合入口共用。
@dataclass
class LaunchSettings:
    share: str
    namespace: str
    use_sim_time: bool
    pose: dict
    logs: list
    propulsion: str


# 先校验导航参数，再将初始位置和艏向转换为浮点数。
def _settings(context):
    from ament_index_python.packages import get_package_share_directory
    navigation = navigation_settings(context)
    pose = {axis: float(_value(context, "robot_" + axis)) for axis in ("x", "y", "z", "yaw")}
    return LaunchSettings(get_package_share_directory("sim_env"), navigation.namespace,
                          navigation.use_sim_time, pose, navigation.logs,
                          navigation.navigation["dynamics.type"])


# 创建仿真器、船模、状态发布和真值定位；感知、决策、航控由各自入口创建。
def _simulation_nodes(context, settings):
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch.substitutions import Command
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue
    from sim_env.windows_display import launch_environment_actions
    namespace, pose = settings.namespace, settings.pose
    # headless 优先关闭两个 GUI；各业务节点仍照常运行。
    headless = _boolean(context, "headless")
    gui = _boolean(context, "gui") and not headless
    rviz = _boolean(context, "rviz") and not headless
    # 通过 xacro 展开 robot_type 指定的船模；此入口明确关闭 IMU/GPS 并启用 LiDAR。
    robot_type = _value(context, "robot_type")
    # 风载插件开关是 Otter 船模的 xacro 参数；WAM-V 船模不挂风载插件，不传该参数。
    wind_args = [" " + argument for argument in
                 xacro_wind_arguments(_value(context, "world"), namespace)] if robot_type == "otter" else []
    layout = " thruster_config:=" + WAMV_THRUSTER_LAYOUTS[settings.propulsion] if robot_type == "wamv" else ""
    description = Command([
        "xacro ", os.path.join(settings.share, "urdf", robot_type, robot_type + ".urdf.xacro"),
        " namespace:=", namespace, XACRO_ARGUMENTS + layout,
        *wind_args,
    ])
    # WAM-V 的推进器插件在 <命名空间>/joint_states 上发两台推进器的实际桨角和螺旋桨转角；
    # joint_state_publisher 以它为数据源，RViz 里的船模才会跟着转桨。Otter 不加，保持原样。
    joint_states = {"use_sim_time": settings.use_sim_time}
    if robot_type == "wamv":
        joint_states["source_list"] = ["/" + namespace + "/joint_states"]
    nodes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")),
            launch_arguments={"world": os.path.join(settings.share, "worlds", _value(context, "world") + ".world"),
                              "gui": "true" if gui else "false", "verbose": "false"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(description, value_type=str),
                          "use_sim_time": settings.use_sim_time, "frame_prefix": namespace + "/"}], output="screen"),
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             parameters=[joint_states], output="screen"),
        Node(package="gazebo_ros", executable="spawn_entity.py", prefix=[sys.executable],
             arguments=["-entity", namespace, "-topic", "robot_description", "-timeout", "120.0",
                        "-x", str(pose["x"]), "-y", str(pose["y"]),
                        "-z", str(pose["z"]), "-Y", str(pose["yaw"])], output="screen"),
        Node(package="sim_env", executable="fake_localization_node", name="fake_localization",
             namespace=namespace, output="screen",
             parameters=[{"model_name": namespace, "use_sim_time": settings.use_sim_time}],
             remappings=_localization_remappings(context)),
    ]
    if rviz:
        nodes.append(Node(
            package="rviz2", executable="rviz2", name="rviz2",
            arguments=["-d", _rviz_config(settings.share, namespace, pose)],
            parameters=[{"use_sim_time": settings.use_sim_time}], output="screen"))
    # 有 GUI 时若 Windows VcXsrv 可达，子进程改走本机 X，而不是 WSLg。
    return [*launch_environment_actions(gui or rviz), *nodes]


# 随包安装的 RViz 配置按 otter 命名空间写固定坐标系、TF 前缀和话题，视角对准默认出生点 (23, -10)；
# 其他命名空间或其他出生点启动时在临时目录生成替换后的副本，视角对准实际出生点。
def _rviz_config(share, namespace, pose):
    source = os.path.join(share, "rviz", "sim_env.rviz")
    at_default = (pose["x"], pose["y"]) == (23.0, -10.0)
    if namespace == "otter" and at_default:
        return source
    with open(source, encoding="utf-8") as stream:
        text = stream.read()
    # Every "otter" in the shipped file is a namespace: TF prefix, fixed frame, topics and the goal tool name.
    text = text.replace("otter", namespace)
    if not at_default:
        text, count = re.subn(r"(Focal Point:\r?\n\s+X: )[^\r\n]*(\r?\n\s+Y: )[^\r\n]*",
                              lambda match: f"{match.group(1)}{pose['x']:g}{match.group(2)}{pose['y']:g}", text)
        if count != 1:
            raise ValueError(f"{source}: expected exactly one view focal point, found {count}")
    path = os.path.join(tempfile.gettempdir(), "sim_env_" + namespace.replace("/", "_") + ".rviz")
    with open(path, "w", encoding="utf-8") as stream:
        stream.write(text)
    return path


# 仅在真值话题不是默认 odom 时改名，避免与接收节点解出的 /otter/odom 双发布。
def _localization_remappings(context):
    topic = _value(context, "localization_odom_topic").strip() or "odom"
    if topic == "odom":
        return []
    return [("odom", topic)]


# 按模块所属包加载 launch，并转发同一组启动参数。
def _include_module(context, name):
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    arguments = {argument: _value(context, argument) for argument in COMMON_ARGUMENT_NAMES}
    if name == "simulation_support":
        arguments["localization_odom_topic"] = _value(context, "localization_odom_topic")
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(MODULE_ENTRIES[name]), "launch", name + ".launch.py")),
        launch_arguments=arguments.items())


# main 组合全部入口，simulation_support 只创建仿真支撑，其余名称转发到所属业务包。
def _launch_setup(context, module):
    settings = _settings(context)
    if module == "main":
        return [_include_module(context, name) for name in MODULE_ENTRIES]
    if module == "simulation_support":
        return [*settings.logs, *_simulation_nodes(context, settings)]
    if module in MODULE_ENTRIES:
        return [_include_module(context, module)]
    raise ValueError(f"Unknown navigation launch module: {module}")


# 用 OpaqueFunction 延迟到 launch 参数可求值时再构造节点动作。
def launch_description(module):
    from launch import LaunchDescription
    from launch.actions import OpaqueFunction
    return LaunchDescription(common_arguments() + [OpaqueFunction(function=_launch_setup, kwargs={"module": module})])

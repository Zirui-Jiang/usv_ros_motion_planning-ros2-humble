"""Start the 0141 -> collision-avoidance target adapter (usv_ladds_targets).

The origin must be the one used by the bridge to decode 0411 (route.yaml
``origin_latitude``/``origin_longitude``), otherwise targets and the own
vessel are shifted against each other.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    arguments = [
        DeclareLaunchArgument("robot_namespace", default_value="otter"),
        DeclareLaunchArgument("origin_latitude", default_value="39.9450901"),
        DeclareLaunchArgument("origin_longitude", default_value="116.3342309"),
        DeclareLaunchArgument("origin_altitude", default_value="0.0"),
        DeclareLaunchArgument("velocity_source", default_value="auto", choices=["auto", "report", "estimate"]),
        DeclareLaunchArgument("speed_scale", default_value="0.514444", description="absSpeed unit to m/s (knots)"),
        DeclareLaunchArgument("default_radius", default_value="5.0"),
        DeclareLaunchArgument("threat_radius_scale", default_value="1.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
    ]
    namespace = LaunchConfiguration("robot_namespace")
    node = Node(
        package="usv_ladds_bridge", executable="usv_ladds_targets_node", name="usv_ladds_targets", output="screen",
        parameters=[{
            "input_topic": "/ladds/targets",
            "output_topic": ["/", namespace, "/perception/targets"],
            "frame_id": [namespace, "/map"],
            "origin_latitude": ParameterValue(LaunchConfiguration("origin_latitude"), value_type=float),
            "origin_longitude": ParameterValue(LaunchConfiguration("origin_longitude"), value_type=float),
            "origin_altitude": ParameterValue(LaunchConfiguration("origin_altitude"), value_type=float),
            "velocity_source": LaunchConfiguration("velocity_source"),
            "speed_scale": ParameterValue(LaunchConfiguration("speed_scale"), value_type=float),
            "default_radius": ParameterValue(LaunchConfiguration("default_radius"), value_type=float),
            "threat_radius_scale": ParameterValue(LaunchConfiguration("threat_radius_scale"), value_type=float),
            "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
        }])
    return LaunchDescription(arguments + [node])

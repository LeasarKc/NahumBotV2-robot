"""Launch de Fase 2: propulsión + twist_mux + TF2 (URDF) + cámara + GPS + IMU + puente web."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory("nahumbot_bringup")
    desc_share = get_package_share_directory("nahumbot_description")

    propulsion_cfg = os.path.join(bringup_share, "config", "propulsion.yaml")
    twist_mux_cfg = os.path.join(bringup_share, "config", "twist_mux.yaml")
    sensors_cfg = os.path.join(bringup_share, "config", "sensors.yaml")
    urdf_xacro = os.path.join(desc_share, "urdf", "nahumbot.urdf.xacro")

    use_sim_arg = DeclareLaunchArgument(
        "use_sim",
        default_value="true",
        description="true = todo simulado; false = hardware real en Raspberry Pi 5",
    )
    port_arg = DeclareLaunchArgument("port", default_value="8050")
    max_speed_arg = DeclareLaunchArgument("max_speed_pct", default_value="100.0")
    enable_camera_arg = DeclareLaunchArgument("enable_camera", default_value="true")
    enable_gps_arg = DeclareLaunchArgument("enable_gps", default_value="true")
    enable_imu_arg = DeclareLaunchArgument("enable_imu", default_value="true")
    log_trajectory_arg = DeclareLaunchArgument("log_trajectory", default_value="false")

    robot_description = ParameterValue(Command(["xacro ", urdf_xacro]), value_type=str)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    propulsion_node = Node(
        package="nahumbot_propulsion",
        executable="propulsion_node",
        name="propulsion_node",
        output="screen",
        parameters=[
            propulsion_cfg,
            {
                "use_sim": ParameterValue(LaunchConfiguration("use_sim"), value_type=bool),
                "max_speed_pct": ParameterValue(LaunchConfiguration("max_speed_pct"), value_type=float),
            },
        ],
    )

    twist_mux_node = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[twist_mux_cfg],
        remappings=[("cmd_vel_out", "/cmd_vel")],
    )

    camera_node = Node(
        package="nahumbot_vision",
        executable="camera_node",
        name="camera_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_camera")),
        parameters=[
            sensors_cfg,
            {"use_sim": ParameterValue(LaunchConfiguration("use_sim"), value_type=bool)},
        ],
    )

    gps_node = Node(
        package="nahumbot_localization",
        executable="gps_node",
        name="gps_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_gps")),
        parameters=[
            sensors_cfg,
            {"use_sim": ParameterValue(LaunchConfiguration("use_sim"), value_type=bool)},
        ],
    )

    imu_node = Node(
        package="nahumbot_localization",
        executable="imu_node",
        name="imu_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_imu")),
        parameters=[
            sensors_cfg,
            {"use_sim": ParameterValue(LaunchConfiguration("use_sim"), value_type=bool)},
        ],
    )

    trajectory_logger_node = Node(
        package="nahumbot_localization",
        executable="trajectory_logger_node",
        name="trajectory_logger_node",
        output="screen",
        parameters=[
            sensors_cfg,
            {"enabled": ParameterValue(LaunchConfiguration("log_trajectory"), value_type=bool)},
        ],
    )

    web_bridge_node = Node(
        package="nahumbot_bridge",
        executable="web_bridge_node",
        name="web_bridge_node",
        output="screen",
        parameters=[
            {"port": ParameterValue(LaunchConfiguration("port"), value_type=int)},
        ],
    )

    return LaunchDescription(
        [
            use_sim_arg,
            port_arg,
            max_speed_arg,
            enable_camera_arg,
            enable_gps_arg,
            enable_imu_arg,
            log_trajectory_arg,
            robot_state_publisher,
            propulsion_node,
            twist_mux_node,
            camera_node,
            gps_node,
            imu_node,
            trajectory_logger_node,
            web_bridge_node,
        ]
    )

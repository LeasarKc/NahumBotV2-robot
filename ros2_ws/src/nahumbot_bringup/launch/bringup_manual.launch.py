"""Launch de Fase 1: propulsión + twist_mux + puente web FastAPI."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory("nahumbot_bringup")
    propulsion_cfg = os.path.join(bringup_share, "config", "propulsion.yaml")
    twist_mux_cfg = os.path.join(bringup_share, "config", "twist_mux.yaml")

    use_sim_arg = DeclareLaunchArgument(
        "use_sim",
        default_value="true",
        description="true = ESCs simulados; false = PWM hardware/lgpio real en Raspberry Pi 5",
    )
    port_arg = DeclareLaunchArgument(
        "port",
        default_value="8050",
        description="Puerto HTTP del puente web FastAPI",
    )
    max_speed_arg = DeclareLaunchArgument(
        "max_speed_pct",
        default_value="100.0",
        description="Límite máximo global de potencia de los motores (0..100)",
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

    web_bridge_node = Node(
        package="nahumbot_bridge",
        executable="web_bridge_node",
        name="web_bridge_node",
        output="screen",
        parameters=[
            {
                "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
            }
        ],
    )

    return LaunchDescription(
        [
            use_sim_arg,
            port_arg,
            max_speed_arg,
            propulsion_node,
            twist_mux_node,
            web_bridge_node,
        ]
    )

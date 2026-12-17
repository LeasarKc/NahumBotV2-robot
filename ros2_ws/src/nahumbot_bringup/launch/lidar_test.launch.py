"""Launch ligero para probar y comparar LiDARs (STL-19P / LD19 / FHL-LD20) sin encender motores."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory("nahumbot_bringup")
    desc_share = get_package_share_directory("nahumbot_description")

    sensors_cfg = os.path.join(bringup_share, "config", "sensors.yaml")
    urdf_xacro = os.path.join(desc_share, "urdf", "nahumbot.urdf.xacro")

    use_sim_arg = DeclareLaunchArgument("use_sim", default_value="false")
    port_arg = DeclareLaunchArgument(
        "lidar_port",
        default_value="auto",
        description="Puerto serial USB del LiDAR (ej. /dev/ttyUSB0 o 'auto')",
    )
    range_max_arg = DeclareLaunchArgument(
        "range_max",
        default_value="12.0",
        description="Alcance máximo en metros (12.0 para LD19/STL-19P, 8.0 para FHL-LD20)",
    )
    angle_offset_arg = DeclareLaunchArgument(
        "angle_offset_deg",
        default_value="0.0",
        description="Desfase angular en grados para alinear la flecha del LiDAR con la proa",
    )
    web_port_arg = DeclareLaunchArgument("port", default_value="8050")

    robot_description = ParameterValue(Command(["xacro ", urdf_xacro]), value_type=str)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    lidar_sim_node = Node(
        package="nahumbot_localization",
        executable="lidar_sim_node",
        name="lidar_sim_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_sim")),
    )

    ldlidar_node = Node(
        package="nahumbot_localization",
        executable="ldlidar_node",
        name="ldlidar_node",
        output="screen",
        condition=UnlessCondition(LaunchConfiguration("use_sim")),
        parameters=[
            sensors_cfg,
            {
                "port": LaunchConfiguration("lidar_port"),
                "range_max": ParameterValue(LaunchConfiguration("range_max"), value_type=float),
                "angle_offset_deg": ParameterValue(
                    LaunchConfiguration("angle_offset_deg"), value_type=float
                ),
            },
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
            range_max_arg,
            angle_offset_arg,
            web_port_arg,
            robot_state_publisher,
            lidar_sim_node,
            ldlidar_node,
            web_bridge_node,
        ]
    )

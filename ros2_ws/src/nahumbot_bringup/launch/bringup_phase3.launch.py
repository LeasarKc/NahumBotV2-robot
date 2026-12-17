"""Launch de Fase 3: propulsión + cámara + detector IA (HSV/YOLO) + control visual + compuerta + puente web."""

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
    vision_collector_cfg = os.path.join(bringup_share, "config", "vision_collector.yaml")
    urdf_xacro = os.path.join(desc_share, "urdf", "nahumbot.urdf.xacro")

    use_sim_arg = DeclareLaunchArgument("use_sim", default_value="true")
    port_arg = DeclareLaunchArgument("port", default_value="8050")
    max_speed_arg = DeclareLaunchArgument("max_speed_pct", default_value="100.0")
    detector_backend_arg = DeclareLaunchArgument(
        "detector_backend",
        default_value="hsv",
        description="Backend de detección: 'hsv' (rápido/sim) o 'yolo' (Ultralytics .pt/.onnx)",
    )
    model_path_arg = DeclareLaunchArgument(
        "model_path",
        default_value="yolo11n.pt",
        description="Ruta o nombre del modelo YOLO (.pt / .onnx / .engine)",
    )
    target_classes_arg = DeclareLaunchArgument(
        "target_classes",
        default_value="",
        description="Filtro de clases separado por comas (ej. 'bottle'; vacío = todas)",
    )
    enable_detector_arg = DeclareLaunchArgument(
        "enable_detector",
        default_value="true",
        description="Pon false en la Pi 5 si trash_detector_node corre en la Jetson Orin Nano",
    )
    enable_servoing_arg = DeclareLaunchArgument("enable_servoing", default_value="false")
    enable_collector_arg = DeclareLaunchArgument("enable_collector", default_value="true")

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
        parameters=[
            sensors_cfg,
            {"use_sim": ParameterValue(LaunchConfiguration("use_sim"), value_type=bool)},
        ],
    )

    trash_detector_node = Node(
        package="nahumbot_vision",
        executable="trash_detector_node",
        name="trash_detector_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_detector")),
        parameters=[
            vision_collector_cfg,
            {
                "backend": LaunchConfiguration("detector_backend"),
                "model_path": LaunchConfiguration("model_path"),
                "target_classes": LaunchConfiguration("target_classes"),
            },
        ],
    )

    visual_servoing_node = Node(
        package="nahumbot_vision",
        executable="visual_servoing_node",
        name="visual_servoing_node",
        output="screen",
        parameters=[
            vision_collector_cfg,
            {"enabled": ParameterValue(LaunchConfiguration("enable_servoing"), value_type=bool)},
        ],
    )

    collector_node = Node(
        package="nahumbot_collector",
        executable="collector_node",
        name="collector_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_collector")),
        parameters=[
            vision_collector_cfg,
            {"use_sim": ParameterValue(LaunchConfiguration("use_sim"), value_type=bool)},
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
            detector_backend_arg,
            model_path_arg,
            target_classes_arg,
            enable_detector_arg,
            enable_servoing_arg,
            enable_collector_arg,
            robot_state_publisher,
            propulsion_node,
            twist_mux_node,
            camera_node,
            trash_detector_node,
            visual_servoing_node,
            collector_node,
            web_bridge_node,
        ]
    )

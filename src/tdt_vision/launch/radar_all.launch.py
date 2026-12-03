import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

sys.path.insert(0, str(Path(__file__).resolve().parent))
from hik_camera_components import declare_camera_params_file, make_hik_camera_components


def generate_launch_description():
    common_extra_arguments = [{"use_intra_process_comms": True}]

    foxglove_node = ComposableNode(
        package="foxglove_bridge",
        plugin="foxglove_bridge::FoxgloveBridge",
        name="foxglove_bridge_node",
        parameters=[{"send_buffer_limit": 1000000000}],
        extra_arguments=common_extra_arguments,
    )

    radar_detect_node = ComposableNode(
        package="tdt_vision",
        plugin="tdt_radar::Detect",
        name="radar_detect_node",
        parameters=[{"car_model": LaunchConfiguration("car_model")}],
        extra_arguments=common_extra_arguments,
    )

    radar_resolve_node = ComposableNode(
        package="tdt_vision",
        plugin="tdt_radar::Resolve",
        name="radar_resolve_node",
        extra_arguments=common_extra_arguments,
    )

    radar_container = ComposableNodeContainer(
        name="camera_detector_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        parameters=[{"thread_num": 4}],
        composable_node_descriptions=[
            *make_hik_camera_components(),
            foxglove_node,
            radar_detect_node,
            radar_resolve_node,
        ],
        output="both",
        emulate_tty=True,
        on_exit=Shutdown(),
    )

    car_model = DeclareLaunchArgument(
        "car_model",
        default_value="tdt",
        choices=["tdt", "whu"],
        description="Ground vehicle detection model.",
    )

    return LaunchDescription([declare_camera_params_file(), car_model, radar_container])

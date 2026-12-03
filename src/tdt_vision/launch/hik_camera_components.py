from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


DRIVER_PACKAGE = "hik_camera_ros2_driver"


def declare_camera_params_file():
    return DeclareLaunchArgument(
        "camera_params_file",
        default_value=PathJoinSubstitution(
            [FindPackageShare(DRIVER_PACKAGE), "config", "camera_params.yaml"]
        ),
        description="Hik camera driver settings YAML.",
    )


def make_hik_camera_components():
    intra_process = [{"use_intra_process_comms": True}]
    camera = ComposableNode(
        package=DRIVER_PACKAGE,
        plugin="hik_camera_ros2_driver::HikCameraRos2DriverNode",
        name="hik_camera_ros2_driver",
        parameters=[
            LaunchConfiguration("camera_params_file"),
            {"camera_count": 1, "cam0.camera_topic": "/camera0/image"},
        ],
        extra_arguments=intra_process,
    )
    # Keep the T-DT camera topic for rectified ground-vision images.
    rectifier = ComposableNode(
        package=DRIVER_PACKAGE,
        plugin="hik_camera_ros2_driver::HikCameraRectifierNode",
        name="camera0_rectifier",
        parameters=[{
            "input_image_topic": "/camera0/image",
            "input_camera_info_topic": "/camera0/camera_info",
            "output_image_topic": "/camera1/image",
            "output_camera_info_topic": "/camera1/camera_info",
        }],
        extra_arguments=intra_process,
    )
    return [camera, rectifier]

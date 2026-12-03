import os
import sys
import yaml
from ament_index_python.packages import get_package_share_directory

sys.path.append(os.path.join(get_package_share_directory('tdt_vision'), 'launch'))
from hik_camera_components import declare_camera_params_file, make_hik_camera_components

from launch_ros.descriptions import ComposableNode
from launch_ros.actions import ComposableNodeContainer
from launch.actions import TimerAction, Shutdown
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    def get_foxglove_node(package, plugin):
        return ComposableNode(
            package=package,
            plugin=plugin,
            name='foxglove_bridge_node',
            parameters=[{'send_buffer_limit': 1000000000}],
            extra_arguments=[{'use_intra_process_comms': True}]
        )

    def get_camera_detector_container(foxglove_node):
        return ComposableNodeContainer(
            name='camera_detector_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                #变向设置启动顺序
                *make_hik_camera_components(),
                foxglove_node,
            ],
            output='both',
            emulate_tty=True,
            on_exit=Shutdown(),
        )


    # 创建节点描述
    foxglove_node = get_foxglove_node('foxglove_bridge', 'foxglove_bridge::FoxgloveBridge')
    # 创建节点容器
    cam_detector = get_camera_detector_container(foxglove_node)
    return LaunchDescription([declare_camera_params_file(), cam_detector])

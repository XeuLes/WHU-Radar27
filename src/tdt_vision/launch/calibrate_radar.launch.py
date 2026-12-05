import os
from pathlib import Path
import sys
import yaml
from ament_index_python.packages import get_package_share_directory

launch_dir = Path(get_package_share_directory('tdt_vision')) / 'launch'
sys.path.append(str(launch_dir))
from hik_camera_components import declare_camera_params_file, make_hik_camera_components

from launch_ros.descriptions import ComposableNode
from launch_ros.actions import ComposableNodeContainer, Node
from launch.actions import TimerAction, Shutdown
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    cv_bridge_libdir = (launch_dir / 'cv_bridge_libdir.txt').read_text(encoding='utf-8').strip()
    library_path = os.pathsep.join(filter(None, (cv_bridge_libdir, os.environ.get('LD_LIBRARY_PATH'))))

    def get_radar_calib_node(package, plugin):
        return ComposableNode(
            package=package,
            plugin=plugin,
            name='radar_calib_node',
            extra_arguments=[{'use_intra_process_comms': True}]
        )        

    def get_camera_detector_container(calib_node):
        return ComposableNodeContainer(
            name='camera_detector_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            additional_env={'LD_LIBRARY_PATH': library_path},
            composable_node_descriptions=[
                #变向设置启动顺序
                *make_hik_camera_components(),
                calib_node
            ],
            output='both',
            emulate_tty=True,
            on_exit=Shutdown(),
        )


    # 创建节点描述
    calib_node = get_radar_calib_node('tdt_vision', 'tdt_radar::Calibrate')

    # 创建节点容器
    cam_detector = get_camera_detector_container(calib_node)

    return LaunchDescription([declare_camera_params_file(), cam_detector])

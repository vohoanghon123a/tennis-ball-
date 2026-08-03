import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('tennis_navigation')
    bridge_config = os.path.join(share, 'config', 'bridge.yaml')

    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='tennis_control_bridge',
            output='screen',
            parameters=[{'config_file': bridge_config}],
        ),
        Node(
            package='tennis_navigation',
            executable='run_grid_navigation',
            name='grid_navigation_node',
            output='screen',
        ),
        Node(
            package='tennis_navigation',
            executable='run_navigation_map',
            name='navigation_map_node',
            output='screen',
        ),
    ])

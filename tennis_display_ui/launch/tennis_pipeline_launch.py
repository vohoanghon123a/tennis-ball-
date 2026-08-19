import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    navigation_share = get_package_share_directory('tennis_navigation')
    bridge_config = os.path.join(
        navigation_share,
        'config',
        'bridge.yaml',
    )

    navigation_parameters = {
        'grid_resolution': 0.25,
        'map_min_x': -9.05,
        'map_max_x': 9.20,
        'map_min_y': -16.0,
        'map_max_y': 0.50,

        'patrol_start_x': -8.55,
        'patrol_start_y': -15.50,
        'patrol_length_x': 8.0,
        'patrol_step_y': 2.0,
        'patrol_end_y': -0.50,
        'patrol_loop': False,

        'camera_forward_offset': 0.281,
        # Gazebo publishes absolute world coordinates for this robot.
        # Adding robot_start_* again would place it outside the planner map.
        'odom_relative_to_start': False,
        'robot_start_x': -8.55,
        'robot_start_y': -15.50,
        'robot_start_yaw': 0.0,

        'ball_trigger_distance': 2.0,
        'goal_tolerance': 0.12,
        'max_linear_speed': 0.35,
        'max_angular_speed': 0.90,
        # Monocular bbox size changes can move one estimated ball by more
        # than the old 0.70 m gate. Keep it associated with the same track.
        'tracking_match_distance': 1.25,
    }

    return LaunchDescription([
        Node(
            package='ros_gz_image',
            executable='image_bridge',
            name='gazebo_image_bridge',
            output='screen',
            arguments=['/tennis/gazebo_image'],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='tennis_control_bridge',
            output='screen',
            parameters=[{'config_file': bridge_config}],
        ),
        Node(
            package='tennis_cam_preprocessing',
            executable='run_cam',
            name='cam_node',
            output='screen',
            parameters=[{
                'input_topic': '/tennis/gazebo_image',
                'output_topic': '/tennis/raw_image',
                'output_size': 320,
                'keep_aspect_ratio': True,
            }],
        ),
        Node(
            package='tennis_ai_detection',
            executable='run_ai',
            name='ai_node',
            output='screen',
        ),
        Node(
            package='tennis_spatial_localization',
            executable='run_local',
            name='local_node',
            output='screen',
        ),
        Node(
            package='tennis_display_ui',
            executable='run_ui',
            name='ui_node',
            output='screen',
        ),
        Node(
            package='tennis_distance',
            executable='run_distance',
            name='distance_node',
            output='screen',
        ),
        Node(
            package='tennis_navigation',
            executable='run_ball_collector',
            name='ball_collector_node',
            output='screen',
            parameters=[{
                'pickup_radius': 1.50,
                'enable_proximity_pickup': False,
            }],
        ),
        Node(
            package='tennis_navigation',
            executable='run_grid_navigation',
            name='grid_navigation_node',
            output='screen',
            parameters=[navigation_parameters],
        ),
        Node(
            package='tennis_navigation',
            executable='run_navigation_map',
            name='navigation_map_node',
            output='screen',
            parameters=[{
                'map_min_x': -9.5,
                'map_max_x': 9.5,
                'map_min_y': -16.5,
                'map_max_y': 0.5,
                'grid_step': 1.0,
                'window_size': 760,
            }],
        ),
    ])

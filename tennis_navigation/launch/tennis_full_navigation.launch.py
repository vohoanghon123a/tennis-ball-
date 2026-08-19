import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    navigation_share = get_package_share_directory('tennis_navigation')
    distance_share = get_package_share_directory('tennis_distance')
    bridge_config = os.path.join(navigation_share, 'config', 'bridge.yaml')
    camera_calibration = os.path.join(
        distance_share, 'config', 'camera_calibration.yaml'
    )

    navigation_parameters = {
        'grid_resolution': 0.25,
        'map_min_x': -9.05,
        'map_max_x': 9.20,
        'map_min_y': -16.0,
        'map_max_y': 0.50,

        # Pose và quỹ đạo hiện tại của robot.
        'patrol_start_x': -8.55,
        'patrol_start_y': -15.50,
        'patrol_length_x': 8.0,
        'patrol_step_y': 1.0,
        'patrol_end_y': -0.50,
        # Lặp lại đường zigzag để thu các bóng bị che khuất hoặc bỏ sót
        # trong lượt quan sát đầu tiên.
        'patrol_loop': True,

        'camera_forward_offset': 0.281,
        'odom_relative_to_start': False,
        'robot_start_x': -8.55,
        'robot_start_y': -15.50,
        'robot_start_yaw': 0.0,

        # Lọc và gom bóng.
        'minimum_confidence': 0.40,
        'minimum_observations': 1,
        # Bóng trong world test cách nhau 0.60-0.76 m; ngưỡng nhỏ hơn một nửa
        # khoảng cách này để tracker không gộp hai instance kề nhau.
        'tracking_match_distance': 1.25,
        'collected_suppression_distance': 1.50,
        'target_deduplication_distance': 1.50,
        'batch_max_count': 25,

        # TSP: chính xác khi ít bóng, heuristic khi nhiều bóng.
        'exact_tsp_limit': 8,
        'tsp_local_search_passes': 4,

        # Điều khiển mượt.
        'goal_tolerance': 0.08,
        'pickup_overshoot': 0.25,
        'waypoint_tolerance': 0.14,
        'max_linear_speed': 0.35,
        'max_angular_speed': 0.90,
        'max_linear_acceleration': 0.55,
        'max_angular_acceleration': 1.80,
        'rotate_only_angle': 0.60,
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
            parameters=[camera_calibration],
        ),
        TimerAction(
            period=5.0,
            actions=[Node(
                package='tennis_navigation',
                executable='run_grid_navigation',
                name='grid_navigation_node',
                output='screen',
                parameters=[navigation_parameters],
            )],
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
                'render_period': 0.08,
            }],
        ),
    ])

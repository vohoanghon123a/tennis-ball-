from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([

        # Node 1: Đọc video/camera và publish ảnh
        Node(
            package='tennis_cam_preprocessing',
            executable='run_cam',
            name='cam_node',
            output='screen'
        ),

        # Node 2: YOLO detect bóng tennis
        Node(
            package='tennis_ai_detection',
            executable='run_ai',
            name='ai_node',
            output='screen'
        ),

        # Node 3: Tính vị trí cũ nếu bạn vẫn muốn giữ
        Node(
            package='tennis_spatial_localization',
            executable='run_local',
            name='local_node',
            output='screen'
        ),

        # Node 4: Hiển thị ảnh + bbox
        Node(
            package='tennis_display_ui',
            executable='run_ui',
            name='ui_node',
            output='screen'
        ),

        # Node 5: Tính khoảng cách X, Y, Z, R
        Node(
            package='tennis_distance',
            executable='run_distance',
            name='distance_node',
            output='screen'
        ),

        # Node 6: Hiển thị map 2D
        Node(
            package='tennis_distance',
            executable='run_map',
            name='map_node',
            output='screen'
        ),
    ])

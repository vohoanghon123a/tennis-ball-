# Chạy pipeline YOLO + navigation cùng lúc

Gazebo vẫn chạy riêng bằng world hiện tại:

```bash
source /opt/ros/jazzy/setup.bash
gz sim -r -v 4 ~/ros2_new/src/tennis_gazebo/worlds/tennis_world.sdf
```

World trên phải chứa model `tennis_robot`, camera `/tennis/gazebo_image`,
DiffDrive nhận `/tennis/cmd_vel` và publish `/tennis/odom`.

Build:

```bash
cd ~/ros2_new
source /opt/ros/jazzy/setup.bash
colcon build --packages-select \
  tennis_cam_preprocessing \
  tennis_ai_detection \
  tennis_spatial_localization \
  tennis_display_ui \
  tennis_distance \
  tennis_navigation \
  --symlink-install
source ~/ros2_new/install/setup.bash
```

Chạy tất cả node ROS 2 bằng một lệnh:

```bash
ros2 launch tennis_navigation tennis_full_navigation.launch.py
```

Không chạy đồng thời `tennis_pipeline_launch.py`, `image_bridge`,
`parameter_bridge` hoặc `run_map`, vì launch mới đã chạy các thành phần đó.

Luồng dữ liệu:

```text
Gazebo camera -> Cam -> AI -> Distance -> GridNavigation
Gazebo odom ---------------------------> GridNavigation
GridNavigation -> ball_world/path/cmd_vel -> NavigationMap + Gazebo
```

DiffDrive odometry bắt đầu từ `(0,0,0)`, nên node đổi nó sang pose world
ban đầu `(0,-10,1.5708)` trước khi lập đường.

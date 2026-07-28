# Tennis Navigation V3 - Zigzag + lấy bóng + quay lại quỹ đạo

## Quỹ đạo mặc định

- Robot bắt đầu tại `(-8.55, -15.50)`.
- Hướng đầu robot: yaw `0 rad`, tức hướng `+X`.
- Mỗi hàng đi ngang `8 m`: từ `X=-8.55` tới `X=-0.55`.
- Sau mỗi hàng, tăng `Y` thêm `1 m` rồi đảo chiều X.
- Quỹ đạo kết thúc tại `Y=-0.50`.

## State machine

1. `PATROL`: đi zigzag.
2. `TO_BALL`: khi camera phát hiện bóng gần hơn `ball_trigger_distance`, lưu waypoint đang đi và đi tới bóng.
3. `BALL_WAIT`: sau khi lấy bóng, dừng ngắn để kiểm tra còn bóng gần đó hay không.
4. `RETURN_TO_ROUTE`: nếu hết bóng gần đó, tìm waypoint zigzag gần nhất trong vùng quanh waypoint đã lưu và quay lại.
5. `COMPLETE`: hoàn thành quỹ đạo.

## Cài đặt

```bash
rm -rf ~/ros2_new/src/tennis_ball/tennis_navigation
unzip -o ~/Downloads/tennis_navigation_zigzag_v3.zip -d ~/ros2_new/src/tennis_ball/

cp \
~/ros2_new/src/tennis_ball/display_launch_patch/tennis_pipeline_launch.py \
~/ros2_new/src/tennis_ball/tennis_display_ui/launch/tennis_pipeline_launch.py
```

Nếu `display_launch_patch` nằm ngoài repository sau khi giải nén, dùng đúng đường dẫn chứa file ZIP đã giải nén.

## Build

```bash
cd ~/ros2_new
source /opt/ros/jazzy/setup.bash
rm -rf build/tennis_navigation install/tennis_navigation
rm -rf build/tennis_display_ui install/tennis_display_ui
colcon build --packages-select \
  tennis_cam_preprocessing \
  tennis_ai_detection \
  tennis_spatial_localization \
  tennis_distance \
  tennis_navigation \
  tennis_display_ui \
  --symlink-install
source install/setup.bash
```

## Chạy

Terminal 1:

```bash
gz sim -r -v 4 ~/ros2_new/src/tennis_gazebo/worlds/tennis_world.sdf
```

Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_new/install/setup.bash
ros2 launch tennis_display_ui tennis_pipeline_launch.py
```

## Topic kiểm tra

```bash
ros2 topic echo /tennis/navigation_status
ros2 topic echo /tennis/cmd_vel
ros2 topic echo /tennis/patrol_path
ros2 topic echo /tennis/navigation_path
ros2 topic echo /tennis/ball_world
```

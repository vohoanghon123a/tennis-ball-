import sys
sys.path.insert(
    0,
    '/home/honvo/ros2_new/tennis_env/lib/python3.12/site-packages'
)

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import cv2
import numpy as np


class MapNode(Node):
    def __init__(self):
        super().__init__('map_node')

        self.distance_sub = self.create_subscription(
            String,
            '/tennis/ball_distance',
            self.distance_callback,
            10
        )

        # ==========================================================
        # MAP THẬT 18m x 18m
        # ==========================================================
        # Trục ngang X: -9m đến +9m
        # Trục dọc Z: 0m đến 18m
        self.x_min_mm = -9000.0
        self.x_max_mm = 9000.0

        self.z_min_mm = 0.0
        self.z_max_mm = 18000.0

        # ==========================================================
        # WINDOW HIỂN THỊ
        # ==========================================================
        self.window_width_px = 720
        self.window_height_px = 720

        self.last_balls = []

        cv2.namedWindow(
            "Tennis Ball Map",
            cv2.WINDOW_NORMAL
        )

        cv2.resizeWindow(
            "Tennis Ball Map",
            self.window_width_px,
            self.window_height_px
        )

        self.get_logger().info(
            "Map node ready | Chỉ hiển thị khoảng cách từ bóng tới camera."
        )

    def world_to_map_pixel(self, x_mm, z_mm):
        px = int(
            (x_mm - self.x_min_mm) /
            (self.x_max_mm - self.x_min_mm) *
            self.window_width_px
        )

        py = int(
            self.window_height_px -
            (z_mm - self.z_min_mm) /
            (self.z_max_mm - self.z_min_mm) *
            self.window_height_px
        )

        return px, py

    def draw_grid(self, img):
        img[:] = 255

        # Lưới mỗi 1m
        grid_step_mm = 1000.0

        # Vẽ lưới dọc
        x = self.x_min_mm
        while x <= self.x_max_mm:
            px, _ = self.world_to_map_pixel(x, 0.0)

            if abs(x) < 1e-6:
                color = (0, 0, 0)
                thickness = 2
            else:
                color = (220, 220, 220)
                thickness = 1

            cv2.line(
                img,
                (px, 0),
                (px, self.window_height_px),
                color,
                thickness
            )

            x += grid_step_mm

        # Vẽ lưới ngang
        z = self.z_min_mm
        while z <= self.z_max_mm:
            _, py = self.world_to_map_pixel(0.0, z)

            if abs(z) < 1e-6:
                color = (0, 0, 0)
                thickness = 2
            else:
                color = (220, 220, 220)
                thickness = 1

            cv2.line(
                img,
                (0, py),
                (self.window_width_px, py),
                color,
                thickness
            )

            z += grid_step_mm

        # Vẽ camera tại X = 0, Z = 0
        cam_px, cam_py = self.world_to_map_pixel(0.0, 0.0)

        cv2.circle(
            img,
            (cam_px, cam_py),
            8,
            (255, 0, 0),
            -1
        )

    def distance_callback(self, msg):
        try:
            if '|' not in msg.data:
                self.get_logger().warn(
                    f"Sai format /tennis/ball_distance: {msg.data}"
                )
                return

            frame_part, balls_part = msg.data.split('|', 1)

            ball_items = balls_part.split(';')
            balls = []

            for item in ball_items:
                data = item.split(',')

                if len(data) != 12:
                    continue

                ball = {
                    "cx": float(data[0]),
                    "cy": float(data[1]),
                    "conf": float(data[2]),
                    "x1": float(data[3]),
                    "y1": float(data[4]),
                    "x2": float(data[5]),
                    "y2": float(data[6]),
                    "box_px": float(data[7]),
                    "x_mm": float(data[8]),
                    "y_mm": float(data[9]),
                    "z_mm": float(data[10]),
                    "r_mm": float(data[11])
                }

                balls.append(ball)

            self.last_balls = balls
            self.draw_map()

        except Exception as e:
            self.get_logger().error(
                f"Map node error: {str(e)}"
            )

    def draw_map(self):
        img = np.zeros(
            (self.window_height_px, self.window_width_px, 3),
            dtype=np.uint8
        )

        self.draw_grid(img)

        cam_px, cam_py = self.world_to_map_pixel(0.0, 0.0)

        for ball in self.last_balls:
            x_mm = ball["x_mm"]
            z_mm = ball["z_mm"]
            r_mm = ball["r_mm"]

            px, py = self.world_to_map_pixel(x_mm, z_mm)

            if not (0 <= px < self.window_width_px):
                continue

            if not (0 <= py < self.window_height_px):
                continue

            # Đường từ camera tới bóng
            cv2.line(
                img,
                (cam_px, cam_py),
                (px, py),
                (0, 0, 255),
                1
            )

            # Vị trí bóng
            cv2.circle(
                img,
                (px, py),
                7,
                (0, 0, 255),
                -1
            )

            # Chỉ in khoảng cách từ camera tới bóng
            distance_text = f"{r_mm / 1000:.2f}m"

            cv2.putText(
                img,
                distance_text,
                (px + 8, py - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 0, 255),
                1
            )

        cv2.imshow("Tennis Ball Map", img)
        cv2.waitKey(1)

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = MapNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Map node stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

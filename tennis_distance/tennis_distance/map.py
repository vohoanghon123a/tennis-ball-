import sys

sys.path.insert(
    0,
    '/home/honvo/ros2_new/tennis_env/lib/python3.12/site-packages'
)

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from std_msgs.msg import String


class MapNode(Node):
    def __init__(self):
        super().__init__('map_node')

        self.distance_sub = self.create_subscription(
            String,
            '/tennis/ball_distance',
            self.distance_callback,
            10
        )

        # ======================================================
        # BẢN ĐỒ THẬT 18 m × 18 m
        # ======================================================
        # Trục ngang X:
        #   -9000 mm đến +9000 mm
        #
        # Trục dọc Z:
        #   0 mm đến 18000 mm
        # ======================================================

        self.x_min_mm = -9000.0
        self.x_max_mm = 9000.0

        self.z_min_mm = 0.0
        self.z_max_mm = 18000.0

        # ======================================================
        # CỬA SỔ HIỂN THỊ
        # ======================================================

        self.window_width_px = 640
        self.window_height_px = 640

        self.last_frame_id = -1
        self.last_balls = []

        self.window_name = 'Tennis Ball Map'

        cv2.namedWindow(
            self.window_name,
            cv2.WINDOW_NORMAL
        )

        cv2.resizeWindow(
            self.window_name,
            self.window_width_px,
            self.window_height_px
        )

        self.get_logger().info(
            'Map node ready | Map: 18 m × 18 m | '
            'X: -9 đến +9 m | Z: 0 đến 18 m'
        )

    def world_to_map_pixel(self, x_mm, z_mm):
        """
        Chuyển tọa độ thật đơn vị mm sang tọa độ pixel.

        X:
            -9000 mm ở mép trái
            +9000 mm ở mép phải

        Z:
            0 mm ở phía dưới
            18000 mm ở phía trên
        """

        x_ratio = (
            x_mm - self.x_min_mm
        ) / (
            self.x_max_mm - self.x_min_mm
        )

        z_ratio = (
            z_mm - self.z_min_mm
        ) / (
            self.z_max_mm - self.z_min_mm
        )

        px = int(
            x_ratio * (self.window_width_px - 1)
        )

        py = int(
            (1.0 - z_ratio)
            * (self.window_height_px - 1)
        )

        return px, py

    def is_inside_map(self, x_mm, z_mm):
        return (
            self.x_min_mm <= x_mm <= self.x_max_mm
            and
            self.z_min_mm <= z_mm <= self.z_max_mm
        )

    def draw_grid(self, img):
        # Nền trắng.
        img[:] = 255

        # Lưới mỗi 1 m = 1000 mm.
        grid_step_mm = 1000.0

        # ======================================================
        # LƯỚI DỌC THEO X
        # ======================================================

        x = self.x_min_mm

        while x <= self.x_max_mm:
            px, _ = self.world_to_map_pixel(
                x,
                self.z_min_mm
            )

            if abs(x) < 1e-6:
                color = (0, 0, 0)
                thickness = 2
            else:
                color = (220, 220, 220)
                thickness = 1

            cv2.line(
                img,
                (px, 0),
                (px, self.window_height_px - 1),
                color,
                thickness
            )

            # Hiện nhãn X cách nhau 3 m.
            if int(abs(x)) % 3000 == 0:
                label = f'{x / 1000:.0f}'

                cv2.putText(
                    img,
                    label,
                    (px + 3, self.window_height_px - 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.35,
                    (80, 80, 80),
                    1
                )

            x += grid_step_mm

        # ======================================================
        # LƯỚI NGANG THEO Z
        # ======================================================

        z = self.z_min_mm

        while z <= self.z_max_mm:
            _, py = self.world_to_map_pixel(
                0.0,
                z
            )

            if abs(z) < 1e-6:
                color = (0, 0, 0)
                thickness = 2
            else:
                color = (220, 220, 220)
                thickness = 1

            cv2.line(
                img,
                (0, py),
                (self.window_width_px - 1, py),
                color,
                thickness
            )

            # Hiện nhãn Z cách nhau 3 m.
            if int(z) % 3000 == 0:
                label = f'{z / 1000:.0f} m'

                cv2.putText(
                    img,
                    label,
                    (5, max(py - 4, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.35,
                    (80, 80, 80),
                    1
                )

            z += grid_step_mm

        # ======================================================
        # CAMERA TẠI GỐC X = 0, Z = 0
        # ======================================================

        cam_px, cam_py = self.world_to_map_pixel(
            0.0,
            0.0
        )

        cv2.circle(
            img,
            (cam_px, cam_py),
            8,
            (255, 0, 0),
            -1
        )

        cv2.putText(
            img,
            'Camera',
            (cam_px + 10, cam_py - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (255, 0, 0),
            1
        )

        # Nhãn trục.
        cv2.putText(
            img,
            'X (m)',
            (self.window_width_px - 45,
             self.window_height_px - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (0, 0, 0),
            1
        )

        cv2.putText(
            img,
            'Z (m)',
            (8, 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (0, 0, 0),
            1
        )

    def distance_callback(self, msg):
        """
        Format đầu vào dự kiến:

        frame_id|
        cx,cy,conf,x1,y1,x2,y2,box_px,x_mm,y_mm,z_mm,r_mm;
        cx,cy,conf,x1,y1,x2,y2,box_px,x_mm,y_mm,z_mm,r_mm;
        ...
        """

        try:
            if '|' not in msg.data:
                self.get_logger().warning(
                    'Sai format /tennis/ball_distance: '
                    f'{msg.data}'
                )
                return

            frame_part, balls_part = msg.data.split(
                '|',
                1
            )

            try:
                frame_id = int(frame_part)
            except ValueError:
                self.get_logger().warning(
                    f'Frame ID không hợp lệ: {frame_part}'
                )
                return

            balls = []

            if balls_part.strip():
                ball_items = balls_part.split(';')

                for ball_index, item in enumerate(
                    ball_items
                ):
                    item = item.strip()

                    if not item:
                        continue

                    data = item.split(',')

                    if len(data) != 12:
                        self.get_logger().warning(
                            f'Bỏ qua bóng {ball_index + 1}: '
                            f'cần 12 trường nhưng nhận '
                            f'{len(data)} trường'
                        )
                        continue

                    try:
                        ball = {
                            'cx': float(data[0]),
                            'cy': float(data[1]),
                            'conf': float(data[2]),
                            'x1': float(data[3]),
                            'y1': float(data[4]),
                            'x2': float(data[5]),
                            'y2': float(data[6]),
                            'box_px': float(data[7]),
                            'x_mm': float(data[8]),
                            'y_mm': float(data[9]),
                            'z_mm': float(data[10]),
                            'r_mm': float(data[11])
                        }

                    except ValueError:
                        self.get_logger().warning(
                            f'Bỏ qua bóng {ball_index + 1}: '
                            'có trường không phải số'
                        )
                        continue

                    balls.append(ball)

            self.last_frame_id = frame_id
            self.last_balls = balls

            self.draw_map()

            if frame_id % 30 == 0:
                self.get_logger().info(
                    f'Map | Frame {frame_id} | '
                    f'Nhận {len(balls)} bóng'
                )

        except Exception as error:
            self.get_logger().error(
                f'Map node error: {error}'
            )

    def draw_map(self):
        img = np.zeros(
            (
                self.window_height_px,
                self.window_width_px,
                3
            ),
            dtype=np.uint8
        )

        self.draw_grid(img)

        cam_px, cam_py = self.world_to_map_pixel(
            0.0,
            0.0
        )

        valid_ball_count = 0

        for ball_index, ball in enumerate(
            self.last_balls
        ):
            x_mm = ball['x_mm']
            z_mm = ball['z_mm']
            r_mm = ball['r_mm']
            conf = ball['conf']

            if not self.is_inside_map(x_mm, z_mm):
                self.get_logger().warning(
                    f'Bóng {ball_index + 1} nằm ngoài map: '
                    f'X={x_mm / 1000:.2f} m, '
                    f'Z={z_mm / 1000:.2f} m'
                )
                continue

            px, py = self.world_to_map_pixel(
                x_mm,
                z_mm
            )

            if not (
                0 <= px < self.window_width_px
                and
                0 <= py < self.window_height_px
            ):
                continue

            valid_ball_count += 1

            # Đường nối từ camera đến bóng.
            cv2.line(
                img,
                (cam_px, cam_py),
                (px, py),
                (0, 0, 255),
                1
            )

            # Vị trí bóng.
            cv2.circle(
                img,
                (px, py),
                7,
                (0, 0, 255),
                -1
            )

            # Số thứ tự bóng.
            cv2.putText(
                img,
                str(ball_index + 1),
                (px - 4, py + 4),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.35,
                (255, 255, 255),
                1
            )

            # Hiển thị khoảng cách và confidence.
            distance_text = (
                f'B{ball_index + 1}: '
                f'{r_mm / 1000:.2f} m '
                f'({conf:.2f})'
            )

            cv2.putText(
                img,
                distance_text,
                (px + 9, max(py - 8, 15)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                (0, 0, 255),
                1
            )

        # Hiển thị thông tin frame.
        status_text = (
            f'Frame: {self.last_frame_id} | '
            f'Balls: {valid_ball_count}'
        )

        cv2.putText(
            img,
            status_text,
            (10, 38),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 0, 0),
            1
        )

        cv2.imshow(
            self.window_name,
            img
        )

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
        node.get_logger().info(
            'Map node stopped.'
        )

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

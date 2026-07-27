import sys

sys.path.insert(
    0,
    '/home/honvo/ros2_new/tennis_env/lib/python3.12/site-packages'
)

import os
import time
from collections import OrderedDict

import cv2
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class UiNode(Node):
    def __init__(self):
        super().__init__('ui_node')

        self.bridge = CvBridge()

        # ======================================================
        # SUBSCRIBERS
        # ======================================================

        # Camera dùng BEST_EFFORT nên UI cũng phải dùng
        # qos_profile_sensor_data.
        self.image_sub = self.create_subscription(
            Image,
            '/tennis/raw_image',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.cam_timing_sub = self.create_subscription(
            String,
            '/tennis/cam_timing',
            self.cam_timing_callback,
            10
        )

        self.pixel_sub = self.create_subscription(
            String,
            '/tennis/pixels',
            self.pixel_callback,
            10
        )

        self.spatial_sub = self.create_subscription(
            String,
            '/tennis/spatial_data',
            self.spatial_callback,
            10
        )

        # ======================================================
        # CACHE
        # ======================================================

        self.frame_cache = OrderedDict()
        self.cam_timing_cache = {}
        self.spatial_cache = {}
        self.draw_cache = {}
        self.logged_frames = set()

        self.max_cache_size = 100

        # ======================================================
        # CSV LOG
        # ======================================================

        run_id = time.strftime('%Y%m%d_%H%M%S')

        self.output_dir = (
            f'/home/honvo/Desktop/NCKH/data_test/'
            f'timing_run_{run_id}'
        )

        os.makedirs(
            self.output_dir,
            exist_ok=True
        )

        self.log_file_path = os.path.join(
            self.output_dir,
            'timing_log.csv'
        )

        with open(
            self.log_file_path,
            'w',
            encoding='utf-8'
        ) as file:
            file.write(
                'frame_id,'
                'node1_send_frame_ms,'
                'node3_compute_position_ms,'
                'node4_draw_display_ms,'
                'total_without_ai_ms,'
                'best_distance_z_mm,'
                'best_conf,'
                'best_cx,'
                'best_cy,'
                'best_diameter_px,'
                'ball_count\n'
            )

        self.window_name = 'Tennis Ball Detection'

        cv2.namedWindow(
            self.window_name,
            cv2.WINDOW_NORMAL
        )

        self.get_logger().info(
            'Node 4: UI sẵn sàng hiển thị nhiều quả bóng.'
        )

        self.get_logger().info(
            f'Node 4: File log: {self.log_file_path}'
        )

    # ==========================================================
    # IMAGE CALLBACK
    # ==========================================================

    def image_callback(self, msg):
        try:
            frame_id = int(msg.header.frame_id)

        except ValueError:
            self.get_logger().warning(
                f'Node 4: frame_id ảnh không phải số: '
                f'{msg.header.frame_id}'
            )
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

        except Exception as error:
            self.get_logger().error(
                f'Node 4: Lỗi chuyển ROS Image sang OpenCV: '
                f'{error}'
            )
            return

        self.frame_cache[frame_id] = frame

        while len(self.frame_cache) > self.max_cache_size:
            self.frame_cache.popitem(last=False)

    # ==========================================================
    # CAMERA TIMING CALLBACK
    # ==========================================================

    def cam_timing_callback(self, msg):
        try:
            data = msg.data.split(',')

            if len(data) != 2:
                return

            frame_id = int(data[0])
            node1_send_ms = float(data[1])

            self.cam_timing_cache[frame_id] = node1_send_ms

            self.trim_dictionary(
                self.cam_timing_cache
            )

            self.try_log_total(frame_id)

        except Exception as error:
            self.get_logger().error(
                f'Node 4: Lỗi đọc /tennis/cam_timing: '
                f'{error}'
            )

    # ==========================================================
    # SPATIAL CALLBACK
    # ==========================================================

    def spatial_callback(self, msg):
        """
        Format mới:

        frame_id|
        cx,cy,conf,diameter_px,distance_z_mm;
        cx,cy,conf,diameter_px,distance_z_mm;
        ...
        """

        try:
            if '|' not in msg.data:
                self.get_logger().warning(
                    'Node 4: Sai format /tennis/spatial_data: '
                    f'{msg.data}'
                )
                return

            frame_part, balls_part = msg.data.split(
                '|',
                1
            )

            frame_id = int(frame_part)
            balls = []

            if balls_part.strip():
                ball_items = balls_part.split(';')

                for item in ball_items:
                    item = item.strip()

                    if not item:
                        continue

                    data = item.split(',')

                    if len(data) != 5:
                        self.get_logger().warning(
                            'Node 4: Bỏ qua spatial item '
                            f'sai format: {item}'
                        )
                        continue

                    try:
                        ball = {
                            'cx': float(data[0]),
                            'cy': float(data[1]),
                            'conf': float(data[2]),
                            'diameter_px': float(data[3]),
                            'distance_z_mm': float(data[4])
                        }

                    except ValueError:
                        continue

                    balls.append(ball)

            self.spatial_cache[frame_id] = {
                'balls': balls,
                'node3_compute_ms': 0.0
            }

            self.trim_dictionary(
                self.spatial_cache
            )

            self.try_log_total(frame_id)

        except Exception as error:
            self.get_logger().error(
                f'Node 4: Lỗi đọc /tennis/spatial_data: '
                f'{error}'
            )

    # ==========================================================
    # PIXEL CALLBACK
    # ==========================================================

    def pixel_callback(self, msg):
        """
        Format:

        frame_id|
        cx,cy,conf,x1,y1,x2,y2;
        cx,cy,conf,x1,y1,x2,y2;
        ...
        """

        try:
            if '|' not in msg.data:
                self.get_logger().warning(
                    'Node 4: Sai format /tennis/pixels: '
                    f'{msg.data}'
                )
                return

            frame_part, boxes_part = msg.data.split(
                '|',
                1
            )

            frame_id = int(frame_part)

            if frame_id not in self.frame_cache:
                self.get_logger().warning(
                    'Node 4: Chưa có ảnh gốc cho '
                    f'frame_id={frame_id}'
                )
                return

            frame = self.frame_cache[frame_id].copy()

            draw_start = time.perf_counter()

            ball_count = 0
            detected_balls = []

            if boxes_part.strip():
                ball_items = boxes_part.split(';')

                for item in ball_items:
                    item = item.strip()

                    if not item:
                        continue

                    data = item.split(',')

                    if len(data) != 7:
                        continue

                    try:
                        cx = int(float(data[0]))
                        cy = int(float(data[1]))
                        conf = float(data[2])

                        x1 = int(float(data[3]))
                        y1 = int(float(data[4]))
                        x2 = int(float(data[5]))
                        y2 = int(float(data[6]))

                    except ValueError:
                        continue

                    if x2 <= x1 or y2 <= y1:
                        continue

                    ball_count += 1

                    detected_balls.append(
                        {
                            'cx': cx,
                            'cy': cy,
                            'conf': conf,
                            'x1': x1,
                            'y1': y1,
                            'x2': x2,
                            'y2': y2
                        }
                    )

                    # Vẽ box cho tất cả quả bóng.
                    cv2.rectangle(
                        frame,
                        (x1, y1),
                        (x2, y2),
                        (0, 255, 0),
                        1,
                        cv2.LINE_8
                    )

                    # Vẽ tâm bóng.
                    cv2.circle(
                        frame,
                        (cx, cy),
                        2,
                        (0, 0, 255),
                        -1
                    )

            # Hiển thị số bóng trên góc ảnh.
            cv2.putText(
                frame,
                f'Balls: {ball_count}',
                (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                1,
                cv2.LINE_AA
            )

            cv2.imshow(
                self.window_name,
                frame
            )

            cv2.waitKey(1)

            node4_draw_ms = (
                time.perf_counter() - draw_start
            ) * 1000.0

            best_ball = None

            if detected_balls:
                best_ball = max(
                    detected_balls,
                    key=lambda ball: ball['conf']
                )

            self.draw_cache[frame_id] = {
                'node4_draw_ms': node4_draw_ms,
                'balls': detected_balls,
                'ball_count': ball_count,
                'best_ball': best_ball
            }

            self.trim_dictionary(
                self.draw_cache
            )

            if frame_id % 10 == 0:
                self.get_logger().info(
                    f'Node 4 | Frame {frame_id} | '
                    f'Draw {ball_count} boxes | '
                    f'Display: {node4_draw_ms:.4f} ms'
                )

            self.try_log_total(frame_id)

        except Exception as error:
            self.get_logger().error(
                f'Node 4: Lỗi vẽ bbox: {error}'
            )

    # ==========================================================
    # CSV LOG
    # ==========================================================

    def try_log_total(self, frame_id):
        if frame_id in self.logged_frames:
            return

        if frame_id not in self.cam_timing_cache:
            return

        if frame_id not in self.spatial_cache:
            return

        if frame_id not in self.draw_cache:
            return

        node1_send_ms = self.cam_timing_cache[frame_id]

        node3_compute_ms = self.spatial_cache[
            frame_id
        ].get(
            'node3_compute_ms',
            0.0
        )

        node4_draw_ms = self.draw_cache[
            frame_id
        ]['node4_draw_ms']

        total_without_ai_ms = (
            node1_send_ms
            + node3_compute_ms
            + node4_draw_ms
        )

        spatial_balls = self.spatial_cache[
            frame_id
        ]['balls']

        best_spatial_ball = None

        if spatial_balls:
            best_spatial_ball = max(
                spatial_balls,
                key=lambda ball: ball['conf']
            )

        if best_spatial_ball is not None:
            distance_z_mm = best_spatial_ball[
                'distance_z_mm'
            ]

            diameter_px = best_spatial_ball[
                'diameter_px'
            ]

            conf = best_spatial_ball['conf']
            cx = best_spatial_ball['cx']
            cy = best_spatial_ball['cy']

        else:
            distance_z_mm = -1.0
            diameter_px = -1.0
            conf = -1.0
            cx = -1.0
            cy = -1.0

        ball_count = self.draw_cache[
            frame_id
        ]['ball_count']

        with open(
            self.log_file_path,
            'a',
            encoding='utf-8'
        ) as file:
            file.write(
                f'{frame_id},'
                f'{node1_send_ms:.4f},'
                f'{node3_compute_ms:.4f},'
                f'{node4_draw_ms:.4f},'
                f'{total_without_ai_ms:.4f},'
                f'{distance_z_mm:.2f},'
                f'{conf:.3f},'
                f'{cx:.1f},'
                f'{cy:.1f},'
                f'{diameter_px:.1f},'
                f'{ball_count}\n'
            )

        self.logged_frames.add(frame_id)

        if frame_id % 10 == 0:
            self.get_logger().info(
                f'TOTAL WITHOUT AI | Frame {frame_id} | '
                f'N1: {node1_send_ms:.4f} ms + '
                f'N3: {node3_compute_ms:.4f} ms + '
                f'N4: {node4_draw_ms:.4f} ms = '
                f'{total_without_ai_ms:.4f} ms'
            )

    # ==========================================================
    # CACHE CLEANUP
    # ==========================================================

    def trim_dictionary(self, cache):
        while len(cache) > self.max_cache_size:
            oldest_key = min(cache.keys())
            cache.pop(oldest_key, None)

    def destroy_node(self):
        cv2.destroyAllWindows()

        self.get_logger().info(
            f'Node 4: Đã lưu log tại: '
            f'{self.log_file_path}'
        )

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = UiNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info(
            'Node 4: Dừng bằng Ctrl+C.'
        )

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

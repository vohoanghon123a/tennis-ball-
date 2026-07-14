import sys
sys.path.insert(
    0,
    '/home/honvo/ros2_new/tennis_env/lib/python3.12/site-packages'
)

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import time
import os
from collections import OrderedDict


class UiNode(Node):
    def __init__(self):
        super().__init__('ui_node')

        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image,
            '/tennis/raw_image',
            self.image_callback,
            10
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

        self.frame_cache = OrderedDict()
        self.cam_timing_cache = {}
        self.spatial_cache = {}
        self.draw_cache = {}
        self.logged_frames = set()

        self.max_cache_size = 100

        run_id = time.strftime("%Y%m%d_%H%M%S")
        self.output_dir = (
            f'/home/honvo/Desktop/NCKH/data_test/timing_run_{run_id}'
        )
        os.makedirs(self.output_dir, exist_ok=True)

        self.log_file_path = os.path.join(
            self.output_dir,
            'timing_log.csv'
        )

        with open(self.log_file_path, 'w') as f:
            f.write(
                "frame_id,"
                "node1_send_frame_ms,"
                "node3_compute_position_ms,"
                "node4_draw_display_ms,"
                "total_without_ai_ms,"
                "distance_z_mm,"
                "conf,"
                "cx,"
                "cy,"
                "diameter_px,"
                "ball_count\n"
            )

        self.get_logger().info(
            "Node 4: UI chỉ vẽ box, không vẽ chữ lên ảnh."
        )
        self.get_logger().info(
            f"Node 4: File log: {self.log_file_path}"
        )

    def image_callback(self, msg):
        try:
            frame_id = int(msg.header.frame_id)
        except Exception:
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )
        except Exception as e:
            self.get_logger().error(
                f"Node 4: Lỗi chuyển ảnh ROS sang OpenCV: {e}"
            )
            return

        self.frame_cache[frame_id] = frame

        while len(self.frame_cache) > self.max_cache_size:
            self.frame_cache.popitem(last=False)

    def cam_timing_callback(self, msg):
        try:
            data = msg.data.split(',')

            if len(data) != 2:
                return

            frame_id = int(data[0])
            node1_send_ms = float(data[1])

            self.cam_timing_cache[frame_id] = node1_send_ms

            self.try_log_total(frame_id)

        except Exception as e:
            self.get_logger().error(
                f"Node 4: Lỗi đọc /tennis/cam_timing: {str(e)}"
            )

    def spatial_callback(self, msg):
        try:
            data = msg.data.split(',')

            if len(data) != 7:
                self.get_logger().warn(
                    f"Node 4: Sai format /tennis/spatial_data: {msg.data}"
                )
                return

            frame_id = int(data[0])

            self.spatial_cache[frame_id] = {
                "cx": float(data[1]),
                "cy": float(data[2]),
                "conf": float(data[3]),
                "diameter_px": float(data[4]),
                "distance_z_mm": float(data[5]),
                "node3_compute_ms": float(data[6])
            }

            if len(self.spatial_cache) > self.max_cache_size:
                oldest_key = sorted(self.spatial_cache.keys())[0]
                self.spatial_cache.pop(oldest_key, None)

            self.try_log_total(frame_id)

        except Exception as e:
            self.get_logger().error(
                f"Node 4: Lỗi đọc /tennis/spatial_data: {str(e)}"
            )

    def pixel_callback(self, msg):
        try:
            if '|' not in msg.data:
                self.get_logger().warn(
                    f"Node 4: Sai format /tennis/pixels: {msg.data}"
                )
                return

            frame_part, boxes_part = msg.data.split('|', 1)
            frame_id = int(frame_part)

            if frame_id not in self.frame_cache:
                self.get_logger().warn(
                    f"Node 4: Chưa có ảnh gốc cho frame_id={frame_id}"
                )
                return

            frame = self.frame_cache[frame_id].copy()

            t4_start = time.perf_counter()

            ball_items = boxes_part.split(';')
            ball_count = 0

            best_conf = -1.0
            best_cx = -1
            best_cy = -1

            for item in ball_items:
                data = item.split(',')

                if len(data) != 7:
                    continue

                cx = int(float(data[0]))
                cy = int(float(data[1]))
                conf = float(data[2])

                x1 = int(float(data[3]))
                y1 = int(float(data[4]))
                x2 = int(float(data[5]))
                y2 = int(float(data[6]))

                ball_count += 1

                # Chỉ vẽ box, không vẽ chữ, không vẽ tọa độ
                cv2.rectangle(
                    frame,
                    (x1, y1),
                    (x2, y2),
                    (0, 255, 0),
                    1,
                    cv2.LINE_8
                )

                if conf > best_conf:
                    best_conf = conf
                    best_cx = cx
                    best_cy = cy

            cv2.imshow("Tennis Ball Detection", frame)
            cv2.waitKey(1)

            t4_end = time.perf_counter()
            node4_draw_ms = (t4_end - t4_start) * 1000.0

            self.draw_cache[frame_id] = {
                "node4_draw_ms": node4_draw_ms,
                "cx": best_cx,
                "cy": best_cy,
                "conf": best_conf,
                "ball_count": ball_count
            }

            if frame_id % 10 == 0:
                self.get_logger().info(
                    f"Node 4 | Frame {frame_id} | "
                    f"Draw {ball_count} boxes | "
                    f"Draw display: {node4_draw_ms:.4f} ms"
                )

            self.try_log_total(frame_id)

        except Exception as e:
            self.get_logger().error(
                f"Node 4: Lỗi vẽ bbox: {str(e)}"
            )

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
        node3_compute_ms = self.spatial_cache[frame_id]["node3_compute_ms"]
        node4_draw_ms = self.draw_cache[frame_id]["node4_draw_ms"]

        total_without_ai_ms = (
            node1_send_ms +
            node3_compute_ms +
            node4_draw_ms
        )

        distance_z_mm = self.spatial_cache[frame_id]["distance_z_mm"]
        diameter_px = self.spatial_cache[frame_id]["diameter_px"]

        cx = self.draw_cache[frame_id]["cx"]
        cy = self.draw_cache[frame_id]["cy"]
        conf = self.draw_cache[frame_id]["conf"]
        ball_count = self.draw_cache[frame_id]["ball_count"]

        with open(self.log_file_path, 'a') as f:
            f.write(
                f"{frame_id},"
                f"{node1_send_ms:.4f},"
                f"{node3_compute_ms:.4f},"
                f"{node4_draw_ms:.4f},"
                f"{total_without_ai_ms:.4f},"
                f"{distance_z_mm:.2f},"
                f"{conf:.3f},"
                f"{cx},"
                f"{cy},"
                f"{diameter_px:.1f},"
                f"{ball_count}\n"
            )

        self.logged_frames.add(frame_id)

        if frame_id % 10 == 0:
            self.get_logger().info(
                f"TOTAL WITHOUT AI | Frame {frame_id} | "
                f"N1: {node1_send_ms:.4f} ms + "
                f"N3: {node3_compute_ms:.4f} ms + "
                f"N4: {node4_draw_ms:.4f} ms = "
                f"{total_without_ai_ms:.4f} ms"
            )

    def destroy_node(self):
        cv2.destroyAllWindows()

        self.get_logger().info(
            f"Node 4: Đã lưu log tại: {self.log_file_path}"
        )

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = UiNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node 4: Dừng bằng Ctrl+C.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

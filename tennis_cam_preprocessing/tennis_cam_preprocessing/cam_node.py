import time

import cv2
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class CamNode(Node):
    def __init__(self):
        super().__init__('cam_node')

        self.bridge = CvBridge()

        # ================= ROS PARAMETERS =================
        # camera_id = 0 tương ứng với /dev/video0
        self.declare_parameter('camera_id', 0)
        self.declare_parameter('camera_width', 640)
        self.declare_parameter('camera_height', 480)
        self.declare_parameter('camera_fps', 30.0)
        self.declare_parameter('output_size', 320)

        self.camera_id = (
            self.get_parameter('camera_id')
            .get_parameter_value()
            .integer_value
        )

        camera_width = (
            self.get_parameter('camera_width')
            .get_parameter_value()
            .integer_value
        )

        camera_height = (
            self.get_parameter('camera_height')
            .get_parameter_value()
            .integer_value
        )

        self.camera_fps = (
            self.get_parameter('camera_fps')
            .get_parameter_value()
            .double_value
        )

        self.output_size = (
            self.get_parameter('output_size')
            .get_parameter_value()
            .integer_value
        )

        # ================= ROS PUBLISHERS =================
        self.image_pub = self.create_publisher(
            Image,
            '/tennis/raw_image',
            10
        )

        self.timing_pub = self.create_publisher(
            String,
            '/tennis/cam_timing',
            10
        )

        # ================= MỞ CAMERA =================
        # Camera ID 0 thường là webcam tích hợp hoặc camera USB đầu tiên.
        self.cap = cv2.VideoCapture(
            self.camera_id,
            cv2.CAP_V4L2
        )

        # Nếu backend V4L2 không mở được thì thử backend mặc định.
        if not self.cap.isOpened():
            self.get_logger().warning(
                "Node 1: Không mở được camera bằng V4L2. "
                "Đang thử backend mặc định."
            )

            self.cap.release()
            self.cap = cv2.VideoCapture(self.camera_id)

        if not self.cap.isOpened():
            raise RuntimeError(
                f"Node 1: Không thể mở camera ID {self.camera_id}. "
                "Hãy kiểm tra /dev/video0, /dev/video1..."
            )

        # Yêu cầu camera sử dụng MJPG để giảm băng thông USB.
        self.cap.set(
            cv2.CAP_PROP_FOURCC,
            cv2.VideoWriter_fourcc(*'MJPG')
        )

        self.cap.set(
            cv2.CAP_PROP_FRAME_WIDTH,
            camera_width
        )

        self.cap.set(
            cv2.CAP_PROP_FRAME_HEIGHT,
            camera_height
        )

        self.cap.set(
            cv2.CAP_PROP_FPS,
            self.camera_fps
        )

        # Giảm số frame cũ được giữ trong buffer.
        self.cap.set(
            cv2.CAP_PROP_BUFFERSIZE,
            1
        )

        actual_width = int(
            self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        )

        actual_height = int(
            self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
        )

        actual_fps = self.cap.get(
            cv2.CAP_PROP_FPS
        )

        self.frame_id = 0
        self.failed_read_count = 0

        self.get_logger().info(
            f"Node 1: Đã mở camera ID {self.camera_id} | "
            f"{actual_width}x{actual_height} | "
            f"FPS yêu cầu: {self.camera_fps:.1f} | "
            f"FPS camera báo về: {actual_fps:.1f}"
        )

        self.get_logger().info(
            "Node 1: Chờ 6 giây để các node khác ổn định..."
        )

        self.startup_timer = self.create_timer(
            6.0,
            self.start_stream
        )

    def start_stream(self):
        self.startup_timer.cancel()

        # Ví dụ 30 FPS tương ứng khoảng 0.0333 giây/frame.
        timer_period = 1.0 / max(self.camera_fps, 1.0)

        self.timer = self.create_timer(
            timer_period,
            self.timer_callback
        )

        self.get_logger().info(
            "Node 1: Bắt đầu lấy hình ảnh từ camera."
        )

    def timer_callback(self):
        t1_start = time.perf_counter()

        ret, frame = self.cap.read()

        if not ret or frame is None:
            self.failed_read_count += 1

            # Tránh in lỗi liên tục làm đầy terminal.
            if self.failed_read_count % 30 == 1:
                self.get_logger().warning(
                    "Node 1: Không đọc được frame từ camera."
                )

            return

        self.failed_read_count = 0
        self.frame_id += 1

        # Giữ kích thước 320x320 giống chương trình cũ.
        resized_frame = cv2.resize(
            frame,
            (self.output_size, self.output_size)
        )

        # Chuyển ảnh OpenCV sang ROS Image.
        img_msg = self.bridge.cv2_to_imgmsg(
            resized_frame,
            encoding='bgr8'
        )

        img_msg.header.frame_id = str(self.frame_id)
        img_msg.header.stamp = self.get_clock().now().to_msg()

        # Publish ảnh camera.
        self.image_pub.publish(img_msg)

        t1_end = time.perf_counter()
        node1_send_ms = (t1_end - t1_start) * 1000.0

        # Publish thời gian xử lý của Node 1.
        timing_msg = String()
        timing_msg.data = (
            f"{self.frame_id},{node1_send_ms:.4f}"
        )

        self.timing_pub.publish(timing_msg)

        self.get_logger().info(
            f"Node 1 | Frame {self.frame_id} | "
            f"Send frame: {node1_send_ms:.4f} ms"
        )

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = CamNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().info(
                "Node 1: Dừng bằng Ctrl+C."
            )

    except Exception as error:
        print(f"Lỗi khi chạy camera node: {error}")

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

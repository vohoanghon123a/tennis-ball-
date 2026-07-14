import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import time


class CamNode(Node):
    def __init__(self):
        super().__init__('cam_node')

        self.bridge = CvBridge()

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

        self.video_path = '/home/honvo/Desktop/NCKH/data_test/tennis ball.mp4'
        self.cap = cv2.VideoCapture(self.video_path)

        if not self.cap.isOpened():
            self.get_logger().error(
                f"Node 1: Không thể mở video: {self.video_path}"
            )
            return

        self.frame_id = 0

        self.get_logger().info(
            "Node 1: Chờ 6 giây để các node khác ổn định..."
        )

        self.startup_timer = self.create_timer(
            6.0,
            self.start_stream
        )

    def start_stream(self):
        self.startup_timer.cancel()

        # 0.03s ~ 33 FPS
        self.timer = self.create_timer(
            0.03,
            self.timer_callback
        )

        self.get_logger().info(
            "Node 1: Bắt đầu phát frame và đo thời gian gửi frame."
        )

    def timer_callback(self):
        t1_start = time.perf_counter()

        ret, frame = self.cap.read()

        if not ret:
            self.get_logger().info(
                "Node 1: Đã đọc hết video."
            )
            self.timer.cancel()
            return

        self.frame_id += 1

        # Resize frame
        resized_frame = cv2.resize(frame, (320, 320))

        # Convert OpenCV image sang ROS Image
        img_msg = self.bridge.cv2_to_imgmsg(
            resized_frame,
            encoding='bgr8'
        )

        img_msg.header.frame_id = str(self.frame_id)
        img_msg.header.stamp = self.get_clock().now().to_msg()

        # Publish ảnh lên topic
        self.image_pub.publish(img_msg)

        t1_end = time.perf_counter()
        node1_send_ms = (t1_end - t1_start) * 1000.0

        # Publish thời gian Node 1
        timing_msg = String()
        timing_msg.data = f"{self.frame_id},{node1_send_ms:.4f}"
        self.timing_pub.publish(timing_msg)

        self.get_logger().info(
            f"Node 1 | Frame {self.frame_id} | Send frame: {node1_send_ms:.4f} ms"
        )

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = CamNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node 1: Dừng bằng Ctrl+C.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

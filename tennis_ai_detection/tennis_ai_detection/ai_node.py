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
from ultralytics import YOLO


class AiNode(Node):
    def __init__(self):
        super().__init__('ai_node')

        self.bridge = CvBridge()

        self.model = YOLO(
            '/home/honvo/Desktop/NCKH/data_test/best (1).pt'
        )

        self.conf_thres = 0.5

        self.image_sub = self.create_subscription(
            Image,
            '/tennis/raw_image',
            self.image_callback,
            1
        )

        self.pixel_pub = self.create_publisher(
            String,
            '/tennis/pixels',
            10
        )

        self.get_logger().info(
            "Node 2: YOLO đã sẵn sàng. Node này không đo thời gian AI."
        )

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )
        except Exception as e:
            self.get_logger().error(
                f"Node 2: Lỗi chuyển ROS Image sang OpenCV: {e}"
            )
            return

        try:
            frame_id = int(msg.header.frame_id)
        except Exception:
            frame_id = -1

        # Chạy YOLO bằng CPU.
        # Không đo thời gian đoạn này vì bạn muốn bỏ qua thời gian AI.
        results = self.model(
            frame,
            device='cpu',
            verbose=False
        )

        detections = []

        for result in results:
            for box in result.boxes:
                conf = float(box.conf[0].cpu().numpy())

                if conf < self.conf_thres:
                    continue

                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()

                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)

                one_detection = (
                    f"{cx},"
                    f"{cy},"
                    f"{conf:.3f},"
                    f"{x1:.1f},"
                    f"{y1:.1f},"
                    f"{x2:.1f},"
                    f"{y2:.1f}"
                )

                detections.append(one_detection)

        if len(detections) == 0:
            return

        pixel_msg = String()

        # Format:
        # frame_id|cx,cy,conf,x1,y1,x2,y2;cx,cy,conf,x1,y1,x2,y2;...
        pixel_msg.data = f"{frame_id}|" + ";".join(detections)

        self.pixel_pub.publish(pixel_msg)

        self.get_logger().info(
            f"Node 2 | Frame {frame_id} | Detect {len(detections)} balls"
        )


def main(args=None):
    rclpy.init(args=args)

    node = AiNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node 2: Dừng bằng Ctrl+C.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

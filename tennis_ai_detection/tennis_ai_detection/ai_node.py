import sys
import math

sys.path.insert(
    0,
    '/home/honvo/ros2_new/tennis_env/lib/python3.12/site-packages'
)

import torch
import rclpy
import cv2
import numpy as np

from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO
from rclpy.qos import qos_profile_sensor_data


def estimate_ball_circle(frame, x1, y1, x2, y2):
    """
    Infer a full circle from visible ball arcs inside a detector ROI.

    Hough voting can recover a centre and radius from a partial arc.  The
    returned quality is the visible fraction of the inferred circumference,
    so downstream ranging can reject severely occluded/ambiguous fits.
    """
    height, width = frame.shape[:2]
    box_size = max(x2 - x1, y2 - y1)
    margin = max(4, int(round(0.35 * box_size)))
    left = max(0, int(math.floor(x1)) - margin)
    top = max(0, int(math.floor(y1)) - margin)
    right = min(width, int(math.ceil(x2)) + margin)
    bottom = min(height, int(math.ceil(y2)) + margin)
    if right - left < 7 or bottom - top < 7:
        return None

    roi = frame[top:bottom, left:right]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    # Wide tennis-yellow range; Hough still supplies the geometric constraint.
    yellow = cv2.inRange(hsv, (20, 45, 40), (95, 255, 255))
    yellow = cv2.morphologyEx(
        yellow, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)
    )
    blurred = cv2.GaussianBlur(yellow, (5, 5), 1.0)
    min_radius = max(2, int(0.20 * box_size))
    max_radius = max(min_radius + 1, int(0.80 * box_size))
    circles = cv2.HoughCircles(
        blurred,
        cv2.HOUGH_GRADIENT,
        dp=1.0,
        minDist=max(4.0, box_size * 0.5),
        param1=60.0,
        param2=6.0,
        minRadius=min_radius,
        maxRadius=max_radius,
    )
    if circles is None:
        return None

    expected_x = 0.5 * (x1 + x2) - left
    expected_y = 0.5 * (y1 + y2) - top
    best = None
    for circle_x, circle_y, radius in circles[0]:
        angles = np.linspace(0.0, 2.0 * np.pi, 72, endpoint=False)
        # Sample slightly inside the voted circumference; exact edge pixels
        # are anti-aliased and frequently classified as background.
        support_radius = max(1.0, 0.78 * radius)
        sample_x = np.rint(
            circle_x + support_radius * np.cos(angles)
        ).astype(int)
        sample_y = np.rint(
            circle_y + support_radius * np.sin(angles)
        ).astype(int)
        valid = (
            (sample_x >= 0) & (sample_x < yellow.shape[1])
            & (sample_y >= 0) & (sample_y < yellow.shape[0])
        )
        if not np.any(valid):
            continue
        visible = np.count_nonzero(yellow[sample_y[valid], sample_x[valid]])
        quality = visible / float(np.count_nonzero(valid))
        centre_error = math.hypot(circle_x - expected_x, circle_y - expected_y)
        score = quality - 0.15 * centre_error / max(radius, 1.0)
        if best is None or score > best[0]:
            best = (score, circle_x, circle_y, radius, quality)

    if best is None or best[4] < 0.20:
        return None
    _, circle_x, circle_y, radius, quality = best
    return (
        float(circle_x + left),
        float(circle_y + top),
        float(2.0 * radius),
        float(quality),
    )


class AiNode(Node):
    def __init__(self):
        super().__init__('ai_node')

        self.bridge = CvBridge()

        # =====================================================
        # CHỌN CPU HOẶC GPU
        # =====================================================
        if torch.cuda.is_available():
            self.device = 'cuda:0'
            self.use_half = True

            self.get_logger().info(
                f"Node 2: CUDA khả dụng | "
                f"GPU: {torch.cuda.get_device_name(0)} | "
                f"PyTorch CUDA: {torch.version.cuda}"
            )
        else:
            self.device = 'cpu'
            self.use_half = False

            self.get_logger().warning(
                "Node 2: CUDA không khả dụng, YOLO sẽ chạy bằng CPU."
            )

        # Dùng để chỉ in thiết bị thật một lần.
        self.device_checked = False

        # =====================================================
        # LOAD MODEL YOLO
        # =====================================================
        self.model_path = (
            '/home/honvo/Desktop/NCKH/best.pt'
        )

        self.model = YOLO(self.model_path)

        self.conf_thres = 0.5

        # =====================================================
        # ROS SUBSCRIBER
        # =====================================================
        self.image_sub = self.create_subscription(
            Image,
            '/tennis/raw_image',
            self.image_callback,
            qos_profile_sensor_data
        )

        # =====================================================
        # ROS PUBLISHER
        # =====================================================
        self.pixel_pub = self.create_publisher(
            String,
            '/tennis/pixels',
            10
        )

        self.get_logger().info(
            f"Node 2: YOLO đã sẵn sàng | "
            f"Device yêu cầu: {self.device} | "
            f"FP16: {self.use_half}"
        )

    def image_callback(self, msg):
        # =====================================================
        # ROS IMAGE → OPENCV IMAGE
        # =====================================================
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

        except Exception as error:
            self.get_logger().error(
                f"Node 2: Lỗi chuyển ROS Image sang OpenCV: "
                f"{error}"
            )
            return

        try:
            frame_id = int(msg.header.frame_id)

        except (TypeError, ValueError):
            frame_id = -1

        # =====================================================
        # YOLO INFERENCE
        # =====================================================
        try:
            results = self.model.predict(
                source=frame,
                imgsz=320,
                conf=self.conf_thres,
                device=self.device,
                quantize='fp16' if self.device == 'cuda:0' else 'fp32',
                verbose=False
            )

        except Exception as error:
            self.get_logger().error(
                f"Node 2: Lỗi chạy YOLO: {error}"
            )
            return

        # Sau inference đầu tiên, kiểm tra model thật sự nằm ở đâu.
        if not self.device_checked:
            try:
                actual_device = next(
                    self.model.model.parameters()
                ).device

                self.get_logger().info(
                    f"Node 2: YOLO thực tế đang chạy trên: "
                    f"{actual_device}"
                )

                if torch.cuda.is_available():
                    allocated_mb = (
                        torch.cuda.memory_allocated(0)
                        / 1024**2
                    )

                    reserved_mb = (
                        torch.cuda.memory_reserved(0)
                        / 1024**2
                    )

                    self.get_logger().info(
                        f"Node 2: GPU memory | "
                        f"Allocated: {allocated_mb:.1f} MB | "
                        f"Reserved: {reserved_mb:.1f} MB"
                    )

            except Exception as error:
                self.get_logger().warning(
                    f"Node 2: Không đọc được device của model: "
                    f"{error}"
                )

            self.device_checked = True

        # =====================================================
        # ĐỌC KẾT QUẢ NHẬN DIỆN
        # =====================================================
        detections = []

        for result in results:
            if result.boxes is None:
                continue

            for box in result.boxes:
                conf = float(
                    box.conf[0].item()
                )

                if conf < self.conf_thres:
                    continue

                x1, y1, x2, y2 = (
                    box.xyxy[0]
                    .detach()
                    .cpu()
                    .tolist()
                )

                cx = int((x1 + x2) / 2.0)
                cy = int((y1 + y2) / 2.0)

                one_detection = (
                    f"{cx},"
                    f"{cy},"
                    f"{conf:.3f},"
                    f"{x1:.1f},"
                    f"{y1:.1f},"
                    f"{x2:.1f},"
                    f"{y2:.1f}"
                )

                circle = estimate_ball_circle(frame, x1, y1, x2, y2)
                if circle is not None:
                    circle_cx, circle_cy, circle_diameter, circle_quality = circle
                    one_detection += (
                        f",{circle_cx:.2f},{circle_cy:.2f},"
                        f"{circle_diameter:.2f},{circle_quality:.3f}"
                    )

                detections.append(one_detection)

        # Không nhận diện được bóng thì không publish.
        if not detections:
            return

        # =====================================================
        # PUBLISH TỌA ĐỘ PIXEL
        # =====================================================
        pixel_msg = String()

        # Format:
        # frame_id|cx,cy,conf,x1,y1,x2,y2;...
        pixel_msg.data = (
            f"{frame_id}|"
            + ";".join(detections)
        )

        self.pixel_pub.publish(pixel_msg)

        self.get_logger().info(
            f"Node 2 | Frame {frame_id} | "
            f"Detect {len(detections)} balls | "
            f"Device: {self.device}"
        )


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = AiNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().info(
                "Node 2: Dừng bằng Ctrl+C."
            )

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

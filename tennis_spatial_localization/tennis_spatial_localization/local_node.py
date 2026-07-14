import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import time


class LocalNode(Node):
    def __init__(self):
        super().__init__('local_node')

        self.pixel_sub = self.create_subscription(
            String,
            '/tennis/pixels',
            self.pixel_callback,
            10
        )

        self.spatial_pub = self.create_publisher(
            String,
            '/tennis/spatial_data',
            10
        )

        self.focal_length_px = 500.0
        self.ball_diameter_mm = 67.0

        self.get_logger().info(
            "Node 3: Sẵn sàng tính vị trí từ dữ liệu Node 2."
        )

    def pixel_callback(self, msg):
        t3_start = time.perf_counter()

        try:
            if '|' not in msg.data:
                self.get_logger().warn(
                    f"Node 3: Sai format /tennis/pixels: {msg.data}"
                )
                return

            frame_part, boxes_part = msg.data.split('|', 1)
            frame_id = int(frame_part)

            ball_items = boxes_part.split(';')

            best_ball = None
            best_conf = -1.0

            for item in ball_items:
                data = item.split(',')

                if len(data) != 7:
                    continue

                cx = float(data[0])
                cy = float(data[1])
                conf = float(data[2])

                x1 = float(data[3])
                y1 = float(data[4])
                x2 = float(data[5])
                y2 = float(data[6])

                # Hiện tại chọn quả có confidence cao nhất để tính khoảng cách.
                # Nếu sau này muốn chọn quả gần camera nhất thì đổi sang bbox lớn nhất.
                if conf > best_conf:
                    best_conf = conf
                    best_ball = {
                        "cx": cx,
                        "cy": cy,
                        "conf": conf,
                        "x1": x1,
                        "y1": y1,
                        "x2": x2,
                        "y2": y2
                    }

            if best_ball is None:
                return

            cx = best_ball["cx"]
            cy = best_ball["cy"]
            conf = best_ball["conf"]

            x1 = best_ball["x1"]
            y1 = best_ball["y1"]
            x2 = best_ball["x2"]
            y2 = best_ball["y2"]

            width_px = x2 - x1
            height_px = y2 - y1
            diameter_px = (width_px + height_px) / 2.0

            if diameter_px <= 0:
                self.get_logger().warn(
                    f"Node 3: diameter_px không hợp lệ: {diameter_px}"
                )
                return

            distance_z_mm = (
                self.ball_diameter_mm * self.focal_length_px
            ) / diameter_px

            t3_end = time.perf_counter()
            node3_compute_ms = (t3_end - t3_start) * 1000.0

            spatial_msg = String()

            # Format:
            # frame_id,cx,cy,conf,diameter_px,distance_z_mm,node3_compute_ms
            spatial_msg.data = (
                f"{frame_id},"
                f"{cx:.1f},"
                f"{cy:.1f},"
                f"{conf:.3f},"
                f"{diameter_px:.1f},"
                f"{distance_z_mm:.2f},"
                f"{node3_compute_ms:.4f}"
            )

            self.spatial_pub.publish(spatial_msg)

            self.get_logger().info(
                f"Node 3 | Frame {frame_id} | "
                f"Best conf: {conf:.3f} | "
                f"Z: {distance_z_mm:.2f} mm | "
                f"Compute: {node3_compute_ms:.4f} ms"
            )

        except Exception as e:
            self.get_logger().error(
                f"Node 3: Lỗi tính toán vị trí: {str(e)}"
            )


def main(args=None):
    rclpy.init(args=args)

    node = LocalNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node 3: Dừng bằng Ctrl+C.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

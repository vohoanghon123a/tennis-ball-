import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import math


class DistanceNode(Node):
    def __init__(self):
        super().__init__('distance_node')

        self.pixel_sub = self.create_subscription(
            String,
            '/tennis/pixels',
            self.pixel_callback,
            10
        )

        self.distance_pub = self.create_publisher(
            String,
            '/tennis/ball_distance',
            10
        )

        # ==========================================================
        # THÔNG SỐ SCALE BAN ĐẦU
        # ==========================================================
        # Quả bóng tennis được xem gần đúng như hình vuông 67 mm x 67 mm.
        self.real_ball_size_mm = 67.0

        # Khoảng cách chuẩn ban đầu: 50 cm = 500 mm.
        self.reference_distance_mm = 500.0

        # Với Raspberry Pi Camera Module 3 standard và ảnh resize 320x320,
        # bóng 67 mm ở 50 cm nên khoảng 33 px.
        # Nếu bạn đổi Node 1 sang resize 640x640 thì dùng khoảng 66 px.
        self.reference_box_px = 33.0

        # Kích thước ảnh đúng với Node 1 hiện tại.
        # Nếu Node 1 resize 320x320 thì để 320, 320.
        self.image_width_px = 320.0
        self.image_height_px = 320.0

        # Tâm ảnh
        self.cx0 = self.image_width_px / 2.0
        self.cy0 = self.image_height_px / 2.0

        # Tính tiêu cự pixel từ mẫu chuẩn:
        # f = Z_ref * P_ref / D_real
        self.focal_px = (
            self.reference_distance_mm * self.reference_box_px
        ) / self.real_ball_size_mm

        self.max_distance_mm = 18000.0

        self.get_logger().info(
            "Distance node ready | "
            f"D_real={self.real_ball_size_mm:.1f} mm | "
            f"Z_ref={self.reference_distance_mm:.1f} mm | "
            f"P_ref={self.reference_box_px:.1f} px | "
            f"focal_px={self.focal_px:.2f}"
        )

    def pixel_callback(self, msg):
        try:
            if '|' not in msg.data:
                self.get_logger().warn(
                    f"Sai format /tennis/pixels: {msg.data}"
                )
                return

            frame_part, boxes_part = msg.data.split('|', 1)
            frame_id = int(frame_part)

            ball_items = boxes_part.split(';')
            output_balls = []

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

                width_px = x2 - x1
                height_px = y2 - y1

                if width_px <= 0 or height_px <= 0:
                    continue

                # Vì quả bóng gần tròn, lấy cạnh trung bình của bbox
                box_side_px = (width_px + height_px) / 2.0

                # Bỏ box quá nhỏ để tránh nhiễu
                if box_side_px < 3.0:
                    continue

                # Bỏ bbox quá méo, vì bóng tennis không nên quá dài/dẹt
                aspect_ratio = width_px / height_px
                if aspect_ratio < 0.5 or aspect_ratio > 1.8:
                    continue

                # ==================================================
                # TÍNH KHOẢNG CÁCH BẰNG PHƯƠNG PHÁP SCALE
                # ==================================================
                # Z = Z_ref * P_ref / P_now
                z_mm = (
                    self.reference_distance_mm *
                    self.reference_box_px
                ) / box_side_px

                # Tính lệch trái/phải so với tâm camera
                x_mm = (
                    (cx - self.cx0) * z_mm
                ) / self.focal_px

                # Tính lệch lên/xuống trong hệ camera
                y_mm = (
                    (cy - self.cy0) * z_mm
                ) / self.focal_px

                # Khoảng cách đường chéo từ camera tới bóng
                r_mm = math.sqrt(
                    x_mm ** 2 +
                    y_mm ** 2 +
                    z_mm ** 2
                )

                if r_mm > self.max_distance_mm:
                    continue

                one_ball = (
                    f"{cx:.1f},"
                    f"{cy:.1f},"
                    f"{conf:.3f},"
                    f"{x1:.1f},"
                    f"{y1:.1f},"
                    f"{x2:.1f},"
                    f"{y2:.1f},"
                    f"{box_side_px:.2f},"
                    f"{x_mm:.2f},"
                    f"{y_mm:.2f},"
                    f"{z_mm:.2f},"
                    f"{r_mm:.2f}"
                )

                output_balls.append(one_ball)

            if len(output_balls) == 0:
                return

            out_msg = String()

            # Format:
            # frame_id|cx,cy,conf,x1,y1,x2,y2,box_px,x_mm,y_mm,z_mm,r_mm;...
            out_msg.data = f"{frame_id}|" + ";".join(output_balls)

            self.distance_pub.publish(out_msg)

            if frame_id % 10 == 0:
                self.get_logger().info(
                    f"Frame {frame_id} | "
                    f"Distance calculated for {len(output_balls)} balls"
                )

        except Exception as e:
            self.get_logger().error(
                f"Distance node error: {str(e)}"
            )


def main(args=None):
    rclpy.init(args=args)

    node = DistanceNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Distance node stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

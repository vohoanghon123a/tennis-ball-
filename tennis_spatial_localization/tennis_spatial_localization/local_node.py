import time

import rclpy

from rclpy.node import Node
from std_msgs.msg import String


class LocalNode(Node):
    def __init__(self):
        super().__init__('local_node')

        # Nhận dữ liệu pixel từ AiNode.
        self.pixel_sub = self.create_subscription(
            String,
            '/tennis/pixels',
            self.pixel_callback,
            10
        )

        # Gửi dữ liệu vị trí của tất cả quả bóng.
        self.spatial_pub = self.create_publisher(
            String,
            '/tennis/spatial_data',
            10
        )

        # Tiêu cự camera theo pixel.
        self.focal_length_px = 500.0

        # Đường kính thật của bóng tennis, đơn vị mm.
        self.ball_diameter_mm = 67.0

        self.get_logger().info(
            'Node 3: Sẵn sàng tính vị trí cho nhiều quả bóng.'
        )

    def pixel_callback(self, msg):
        """
        Format dữ liệu nhận từ AiNode:

        frame_id|cx,cy,conf,x1,y1,x2,y2;
                 cx,cy,conf,x1,y1,x2,y2;
                 ...

        Format dữ liệu publish:

        frame_id|cx,cy,conf,diameter_px,distance_z_mm;
                 cx,cy,conf,diameter_px,distance_z_mm;
                 ...
        """

        start_time = time.perf_counter()

        try:
            # =================================================
            # KIỂM TRA FORMAT ĐẦU VÀO
            # =================================================

            if '|' not in msg.data:
                self.get_logger().warning(
                    f'Node 3: Sai format /tennis/pixels: {msg.data}'
                )
                return

            frame_part, boxes_part = msg.data.split('|', 1)

            try:
                frame_id = int(frame_part)
            except ValueError:
                self.get_logger().warning(
                    f'Node 3: frame_id không hợp lệ: {frame_part}'
                )
                return

            # Không có bóng trong frame.
            if not boxes_part.strip():
                empty_msg = String()
                empty_msg.data = f'{frame_id}|'
                self.spatial_pub.publish(empty_msg)

                self.get_logger().info(
                    f'Node 3 | Frame {frame_id} | Không có bóng'
                )
                return

            ball_items = boxes_part.split(';')
            spatial_results = []

            # =================================================
            # TÍNH KHOẢNG CÁCH CHO TẤT CẢ QUẢ BÓNG
            # =================================================

            for ball_index, item in enumerate(ball_items):
                item = item.strip()

                if not item:
                    continue

                data = item.split(',')

                if len(data) != 7:
                    self.get_logger().warning(
                        f'Node 3: Bỏ qua bóng {ball_index + 1}, '
                        f'sai số trường: {item}'
                    )
                    continue

                try:
                    cx = float(data[0])
                    cy = float(data[1])
                    conf = float(data[2])

                    x1 = float(data[3])
                    y1 = float(data[4])
                    x2 = float(data[5])
                    y2 = float(data[6])

                except ValueError:
                    self.get_logger().warning(
                        f'Node 3: Bỏ qua bóng {ball_index + 1}, '
                        f'dữ liệu không phải số: {item}'
                    )
                    continue

                width_px = x2 - x1
                height_px = y2 - y1

                if width_px <= 0 or height_px <= 0:
                    self.get_logger().warning(
                        f'Node 3: Bỏ qua bóng {ball_index + 1}, '
                        f'bbox không hợp lệ: '
                        f'width={width_px:.2f}, '
                        f'height={height_px:.2f}'
                    )
                    continue

                # Trung bình chiều rộng và chiều cao bbox.
                diameter_px = (width_px + height_px) / 2.0

                if diameter_px <= 0:
                    continue

                # Công thức camera pinhole:
                # Z = D_real × focal_length / D_pixel
                distance_z_mm = (
                    self.ball_diameter_mm
                    * self.focal_length_px
                    / diameter_px
                )

                spatial_results.append(
                    {
                        'cx': cx,
                        'cy': cy,
                        'conf': conf,
                        'diameter_px': diameter_px,
                        'distance_z_mm': distance_z_mm
                    }
                )

            # =================================================
            # PUBLISH KẾT QUẢ
            # =================================================

            compute_time_ms = (
                time.perf_counter() - start_time
            ) * 1000.0

            output_items = []

            for ball in spatial_results:
                output_items.append(
                    f"{ball['cx']:.1f},"
                    f"{ball['cy']:.1f},"
                    f"{ball['conf']:.3f},"
                    f"{ball['diameter_px']:.1f},"
                    f"{ball['distance_z_mm']:.2f}"
                )

            spatial_msg = String()

            # Ví dụ:
            # 125|160,200,0.91,14.5,2310.34;
            #     110,205,0.85,10.2,3284.31
            spatial_msg.data = (
                f'{frame_id}|'
                + ';'.join(output_items)
            )

            self.spatial_pub.publish(spatial_msg)

            # =================================================
            # LOG KẾT QUẢ
            # =================================================

            if not spatial_results:
                self.get_logger().info(
                    f'Node 3 | Frame {frame_id} | '
                    f'Không có bbox hợp lệ | '
                    f'Compute: {compute_time_ms:.4f} ms'
                )
                return

            distance_text = ', '.join(
                f"Bóng {index + 1}: "
                f"{ball['distance_z_mm']:.0f} mm"
                for index, ball in enumerate(spatial_results)
            )

            self.get_logger().info(
                f'Node 3 | Frame {frame_id} | '
                f'Localized {len(spatial_results)} balls | '
                f'{distance_text} | '
                f'Compute: {compute_time_ms:.4f} ms'
            )

        except Exception as error:
            self.get_logger().error(
                f'Node 3: Lỗi tính toán vị trí: {error}'
            )


def main(args=None):
    rclpy.init(args=args)

    node = LocalNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info(
            'Node 3: Dừng bằng Ctrl+C.'
        )

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

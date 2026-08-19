"""Adapt the canonical distance result for legacy spatial-data consumers."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class LocalNode(Node):
    """Forward distance-node results without recalculating distance."""

    def __init__(self):
        super().__init__('local_node')
        self.create_subscription(
            String,
            '/tennis/ball_distance',
            self.distance_callback,
            10,
        )
        self.spatial_pub = self.create_publisher(
            String, '/tennis/spatial_data', 10
        )
        self.get_logger().info(
            'Node 3 dùng kết quả distance node; không tính distance lần hai.'
        )

    def distance_callback(self, msg):
        """Convert the 12-field result to the legacy 5-field format."""
        if '|' not in msg.data:
            self.get_logger().warning(
                f'Sai format /tennis/ball_distance: {msg.data}'
            )
            return

        frame_part, balls_part = msg.data.split('|', 1)
        try:
            frame_id = int(frame_part)
        except ValueError:
            self.get_logger().warning(f'frame_id không hợp lệ: {frame_part}')
            return

        output_items = []
        for item in balls_part.split(';'):
            if not item.strip():
                continue
            fields = item.split(',')
            if len(fields) != 12:
                self.get_logger().warning(
                    f'Bỏ qua distance result sai số trường: {item}'
                )
                continue
            try:
                cx = float(fields[0])
                cy = float(fields[1])
                confidence = float(fields[2])
                diameter_px = float(fields[7])
                z_mm = float(fields[10])
            except ValueError:
                self.get_logger().warning(
                    f'Bỏ qua distance result không phải số: {item}'
                )
                continue
            output_items.append(
                f'{cx:.1f},{cy:.1f},{confidence:.3f},'
                f'{diameter_px:.1f},{z_mm:.2f}'
            )

        output = String()
        output.data = f'{frame_id}|' + ';'.join(output_items)
        self.spatial_pub.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = LocalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

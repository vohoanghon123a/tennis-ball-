import math
from typing import List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String


class NavigationMapNode(Node):
    """Hiển thị grid, zigzag, robot, bóng, target và đường A*."""

    def __init__(self) -> None:
        super().__init__('navigation_map_node')

        self.declare_parameter('map_min_x', -9.5)
        self.declare_parameter('map_max_x', 9.5)
        self.declare_parameter('map_min_y', -16.5)
        self.declare_parameter('map_max_y', 0.5)
        self.declare_parameter('grid_step', 1.0)
        self.declare_parameter('window_size', 760)

        self.map_min_x = float(self.get_parameter('map_min_x').value)
        self.map_max_x = float(self.get_parameter('map_max_x').value)
        self.map_min_y = float(self.get_parameter('map_min_y').value)
        self.map_max_y = float(self.get_parameter('map_max_y').value)
        self.grid_step = float(self.get_parameter('grid_step').value)
        self.window_size = int(self.get_parameter('window_size').value)

        self.robot_pose: Optional[Tuple[float, float, float]] = None
        self.balls: List[Tuple[float, float]] = []
        self.path: List[Tuple[float, float]] = []
        self.patrol_path: List[Tuple[float, float]] = []
        self.target: Optional[Tuple[float, float]] = None
        self.resume_point: Optional[Tuple[float, float]] = None
        self.status = 'Chờ dữ liệu...'

        self.create_subscription(
            PoseStamped,
            '/tennis/robot_world_pose',
            self.robot_pose_callback,
            10,
        )
        self.create_subscription(
            PoseArray,
            '/tennis/ball_world',
            self.ball_callback,
            10,
        )
        self.create_subscription(
            Path,
            '/tennis/navigation_path',
            self.path_callback,
            10,
        )
        self.create_subscription(
            Path,
            '/tennis/patrol_path',
            self.patrol_path_callback,
            10,
        )
        self.create_subscription(
            PoseStamped,
            '/tennis/target_ball',
            self.target_callback,
            10,
        )
        self.create_subscription(
            PoseStamped,
            '/tennis/patrol_resume_point',
            self.resume_callback,
            10,
        )
        self.create_subscription(
            String,
            '/tennis/navigation_status',
            self.status_callback,
            10,
        )

        self.window_name = 'Tennis Zigzag Navigation Map'
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(
            self.window_name,
            self.window_size,
            self.window_size,
        )

        self.timer = self.create_timer(0.05, self.draw)
        self.get_logger().info('Zigzag navigation map ready.')

    @staticmethod
    def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def robot_pose_callback(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = self.quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.robot_pose = (p.x, p.y, yaw)

    def ball_callback(self, msg: PoseArray) -> None:
        self.balls = [
            (pose.position.x, pose.position.y)
            for pose in msg.poses
        ]

    def path_callback(self, msg: Path) -> None:
        self.path = [
            (pose.pose.position.x, pose.pose.position.y)
            for pose in msg.poses
        ]

    def patrol_path_callback(self, msg: Path) -> None:
        self.patrol_path = [
            (pose.pose.position.x, pose.pose.position.y)
            for pose in msg.poses
        ]

    def target_callback(self, msg: PoseStamped) -> None:
        x = msg.pose.position.x
        y = msg.pose.position.y
        self.target = (x, y) if math.isfinite(x) and math.isfinite(y) else None

    def resume_callback(self, msg: PoseStamped) -> None:
        x = msg.pose.position.x
        y = msg.pose.position.y
        self.resume_point = (
            (x, y) if math.isfinite(x) and math.isfinite(y) else None
        )

    def status_callback(self, msg: String) -> None:
        self.status = msg.data

    def world_to_pixel(self, x: float, y: float) -> Tuple[int, int]:
        x_ratio = (x - self.map_min_x) / (
            self.map_max_x - self.map_min_x
        )
        y_ratio = (y - self.map_min_y) / (
            self.map_max_y - self.map_min_y
        )
        px = int(x_ratio * (self.window_size - 1))
        py = int((1.0 - y_ratio) * (self.window_size - 1))
        return px, py

    def draw_grid(self, image: np.ndarray) -> None:
        image[:] = 248

        x = math.ceil(self.map_min_x / self.grid_step) * self.grid_step
        while x <= self.map_max_x + 1e-9:
            px, _ = self.world_to_pixel(x, self.map_min_y)
            cv2.line(
                image,
                (px, 0),
                (px, self.window_size - 1),
                (220, 220, 220),
                1,
            )
            cv2.putText(
                image,
                f'{x:.0f}',
                (px + 3, self.window_size - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.35,
                (90, 90, 90),
                1,
            )
            x += self.grid_step

        y = math.ceil(self.map_min_y / self.grid_step) * self.grid_step
        while y <= self.map_max_y + 1e-9:
            _, py = self.world_to_pixel(self.map_min_x, y)
            cv2.line(
                image,
                (0, py),
                (self.window_size - 1, py),
                (220, 220, 220),
                1,
            )
            cv2.putText(
                image,
                f'{y:.0f} m',
                (5, max(py - 4, 15)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.35,
                (90, 90, 90),
                1,
            )
            y += self.grid_step

        # Biên world mô phỏng gần đúng.
        left, bottom = self.world_to_pixel(-9.0, -16.0)
        right, top = self.world_to_pixel(9.0, 0.0)
        cv2.rectangle(
            image,
            (left, top),
            (right, bottom),
            (120, 120, 120),
            2,
        )

    def draw_polyline(
        self,
        image: np.ndarray,
        points_world: List[Tuple[float, float]],
        color: Tuple[int, int, int],
        thickness: int,
    ) -> None:
        if len(points_world) < 2:
            return

        points = np.array(
            [self.world_to_pixel(x, y) for x, y in points_world],
            dtype=np.int32,
        )
        cv2.polylines(image, [points], False, color, thickness)

    def draw(self) -> None:
        image = np.zeros(
            (self.window_size, self.window_size, 3),
            dtype=np.uint8,
        )
        self.draw_grid(image)

        # Toàn bộ quỹ đạo zigzag.
        self.draw_polyline(image, self.patrol_path, (170, 110, 30), 2)

        # Đường A* đang chạy.
        self.draw_polyline(image, self.path, (0, 150, 0), 3)

        for index, (x, y) in enumerate(self.balls, start=1):
            px, py = self.world_to_pixel(x, y)
            cv2.circle(image, (px, py), 7, (0, 0, 255), -1)
            cv2.putText(
                image,
                f'B{index}',
                (px + 8, py - 6),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.40,
                (0, 0, 180),
                1,
            )

        if self.target is not None:
            tx, ty = self.world_to_pixel(*self.target)
            cv2.circle(image, (tx, ty), 13, (0, 200, 255), 2)
            cv2.putText(
                image,
                'BALL',
                (tx + 15, ty + 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.42,
                (0, 130, 200),
                1,
            )

        if self.resume_point is not None:
            rx, ry = self.world_to_pixel(*self.resume_point)
            cv2.drawMarker(
                image,
                (rx, ry),
                (180, 0, 180),
                cv2.MARKER_CROSS,
                18,
                2,
            )
            cv2.putText(
                image,
                'RETURN',
                (rx + 10, ry + 14),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                (140, 0, 140),
                1,
            )

        if self.robot_pose is not None:
            x, y, yaw = self.robot_pose
            px, py = self.world_to_pixel(x, y)
            cv2.circle(image, (px, py), 9, (255, 0, 0), -1)

            arrow_length = 24
            end = (
                int(px + arrow_length * math.cos(yaw)),
                int(py - arrow_length * math.sin(yaw)),
            )
            cv2.arrowedLine(
                image,
                (px, py),
                end,
                (255, 0, 0),
                3,
                tipLength=0.35,
            )
            cv2.putText(
                image,
                'ROBOT',
                (px + 11, py + 15),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.42,
                (180, 0, 0),
                1,
            )

        cv2.rectangle(
            image,
            (5, 5),
            (self.window_size - 5, 42),
            (255, 255, 255),
            -1,
        )
        cv2.putText(
            image,
            self.status[:105],
            (12, 29),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 0, 0),
            1,
        )

        cv2.imshow(self.window_name, image)
        cv2.waitKey(1)

    def destroy_node(self) -> bool:
        cv2.destroyAllWindows()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavigationMapNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Navigation map dừng bằng Ctrl+C.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

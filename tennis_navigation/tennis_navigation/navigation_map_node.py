from __future__ import annotations

import math
from typing import List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String

WorldPoint = Tuple[float, float]


class NavigationMapNode(Node):
    """Display patrol, optimized batch route, current A* path and robot pose."""

    def __init__(self) -> None:
        super().__init__('navigation_map_node')

        self.declare_parameter('map_min_x', -9.5)
        self.declare_parameter('map_max_x', 9.5)
        self.declare_parameter('map_min_y', -16.5)
        self.declare_parameter('map_max_y', 0.5)
        self.declare_parameter('grid_step', 1.0)
        self.declare_parameter('window_size', 760)
        self.declare_parameter('render_period', 0.08)

        self.map_min_x = float(self.get_parameter('map_min_x').value)
        self.map_max_x = float(self.get_parameter('map_max_x').value)
        self.map_min_y = float(self.get_parameter('map_min_y').value)
        self.map_max_y = float(self.get_parameter('map_max_y').value)
        self.grid_step = float(self.get_parameter('grid_step').value)
        self.window_size = int(self.get_parameter('window_size').value)
        self.render_period = float(self.get_parameter('render_period').value)

        self.robot_pose: Optional[Tuple[float, float, float]] = None
        self.balls: List[WorldPoint] = []
        self.path: List[WorldPoint] = []
        self.patrol_path: List[WorldPoint] = []
        self.batch_route: List[WorldPoint] = []
        self.target: Optional[WorldPoint] = None
        self.resume_point: Optional[WorldPoint] = None
        self.status = 'Chờ dữ liệu...'
        self.metrics = ''

        self.create_subscription(PoseStamped, '/tennis/robot_world_pose', self.robot_callback, 10)
        self.create_subscription(PoseArray, '/tennis/ball_world', self.ball_callback, 10)
        self.create_subscription(Path, '/tennis/navigation_path', self.path_callback, 10)
        self.create_subscription(Path, '/tennis/patrol_path', self.patrol_callback, 10)
        self.create_subscription(Path, '/tennis/batch_route', self.batch_callback, 10)
        self.create_subscription(PoseStamped, '/tennis/target_ball', self.target_callback, 10)
        self.create_subscription(PoseStamped, '/tennis/patrol_resume_point', self.resume_callback, 10)
        self.create_subscription(String, '/tennis/navigation_status', self.status_callback, 10)
        self.create_subscription(String, '/tennis/navigation_metrics', self.metrics_callback, 10)

        self.window_name = 'Tennis Batch Navigation Map'
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window_name, self.window_size, self.window_size)
        self.create_timer(self.render_period, self.draw)
        self.get_logger().info('Batch navigation map ready.')

    @staticmethod
    def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def robot_callback(self, msg: PoseStamped) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        self.robot_pose = (p.x, p.y, self.quaternion_to_yaw(q.x, q.y, q.z, q.w))

    def ball_callback(self, msg: PoseArray) -> None:
        self.balls = [(pose.position.x, pose.position.y) for pose in msg.poses]

    @staticmethod
    def path_points(msg: Path) -> List[WorldPoint]:
        return [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]

    def path_callback(self, msg: Path) -> None:
        self.path = self.path_points(msg)

    def patrol_callback(self, msg: Path) -> None:
        self.patrol_path = self.path_points(msg)

    def batch_callback(self, msg: Path) -> None:
        self.batch_route = self.path_points(msg)

    @staticmethod
    def finite_point(msg: PoseStamped) -> Optional[WorldPoint]:
        x, y = msg.pose.position.x, msg.pose.position.y
        return (x, y) if math.isfinite(x) and math.isfinite(y) else None

    def target_callback(self, msg: PoseStamped) -> None:
        self.target = self.finite_point(msg)

    def resume_callback(self, msg: PoseStamped) -> None:
        self.resume_point = self.finite_point(msg)

    def status_callback(self, msg: String) -> None:
        self.status = msg.data

    def metrics_callback(self, msg: String) -> None:
        self.metrics = msg.data

    def world_to_pixel(self, x: float, y: float) -> Tuple[int, int]:
        x_ratio = (x - self.map_min_x) / (self.map_max_x - self.map_min_x)
        y_ratio = (y - self.map_min_y) / (self.map_max_y - self.map_min_y)
        return (
            int(x_ratio * (self.window_size - 1)),
            int((1.0 - y_ratio) * (self.window_size - 1)),
        )

    def draw_grid(self, image: np.ndarray) -> None:
        image[:] = 248
        x = math.ceil(self.map_min_x / self.grid_step) * self.grid_step
        while x <= self.map_max_x + 1e-9:
            px, _ = self.world_to_pixel(x, self.map_min_y)
            cv2.line(image, (px, 0), (px, self.window_size - 1), (222, 222, 222), 1)
            x += self.grid_step
        y = math.ceil(self.map_min_y / self.grid_step) * self.grid_step
        while y <= self.map_max_y + 1e-9:
            _, py = self.world_to_pixel(self.map_min_x, y)
            cv2.line(image, (0, py), (self.window_size - 1, py), (222, 222, 222), 1)
            y += self.grid_step

    def draw_polyline(self, image: np.ndarray, points: List[WorldPoint], color, thickness: int) -> None:
        if len(points) < 2:
            return
        pixels = np.array([self.world_to_pixel(*point) for point in points], dtype=np.int32)
        cv2.polylines(image, [pixels], False, color, thickness)

    def draw(self) -> None:
        image = np.zeros((self.window_size, self.window_size, 3), dtype=np.uint8)
        self.draw_grid(image)

        # Zigzag planned path, optimized batch sequence, and current A* subpath.
        self.draw_polyline(image, self.patrol_path, (170, 110, 30), 2)
        self.draw_polyline(image, self.batch_route, (190, 0, 190), 2)
        self.draw_polyline(image, self.path, (0, 150, 0), 3)

        for index, point in enumerate(self.balls, start=1):
            px, py = self.world_to_pixel(*point)
            cv2.circle(image, (px, py), 7, (0, 0, 255), -1)
            cv2.putText(image, f'B{index}', (px + 8, py - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 0, 170), 1)

        if self.target is not None:
            px, py = self.world_to_pixel(*self.target)
            cv2.circle(image, (px, py), 13, (0, 190, 255), 2)

        if self.resume_point is not None:
            px, py = self.world_to_pixel(*self.resume_point)
            cv2.drawMarker(image, (px, py), (180, 0, 180), cv2.MARKER_CROSS, 18, 2)

        if self.robot_pose is not None:
            x, y, yaw = self.robot_pose
            px, py = self.world_to_pixel(x, y)
            cv2.circle(image, (px, py), 9, (255, 0, 0), -1)
            endpoint = (
                int(px + 24 * math.cos(yaw)),
                int(py - 24 * math.sin(yaw)),
            )
            cv2.arrowedLine(image, (px, py), endpoint, (255, 0, 0), 3, tipLength=0.35)

        cv2.rectangle(image, (5, 5), (self.window_size - 5, 58), (255, 255, 255), -1)
        cv2.putText(image, self.status[:110], (12, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (0, 0, 0), 1)
        cv2.putText(image, self.metrics[:110], (12, 49), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (60, 60, 60), 1)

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

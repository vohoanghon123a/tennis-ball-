"""Logically collect a Gazebo ball reached by the robot."""

from __future__ import annotations

import math
from typing import Optional

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


# Ball models are visual landmarks and never removed from Gazebo.
INITIAL_BALL_POSITIONS = {
    'tennis_ball_1': (-7.10, -15.55), 'tennis_ball_2': (-3.90, -15.15),
    'tennis_ball_3': (-6.90, -14.55), 'tennis_ball_4': (-5.05, -14.55),
    'tennis_ball_5': (-3.20, -14.55), 'tennis_ball_6': (-7.20, -13.45),
    'tennis_ball_7': (-5.35, -13.38), 'tennis_ball_8': (-2.90, -13.25),
    'tennis_ball_9': (-2.25, -13.32), 'tennis_ball_10': (-6.70, -12.55),
    'tennis_ball_11': (-6.35, -12.30), 'tennis_ball_12': (-5.95, -12.62),
    'tennis_ball_13': (-7.65, -11.15), 'tennis_ball_14': (-1.05, -11.80),
    'tennis_ball_15': (-4.65, -15.00), 'tennis_ball_16': (-3.20, -14.00),
    'tennis_ball_17': (-7.00, -11.62), 'tennis_ball_18': (-5.20, -11.38),
    'tennis_ball_19': (-3.00, -11.48), 'tennis_ball_20': (-1.15, -11.48),
}


class BallCollectorNode(Node):
    """Mark the nearest ball collected, optionally deleting its model."""

    def __init__(self) -> None:
        super().__init__('ball_collector_node')
        self.declare_parameter('world_name', 'tennis_world')
        # Từ tâm robot tới mép collector khoảng 0.38 m; cộng bán kính bóng.
        self.declare_parameter('pickup_radius', 0.45)
        self.declare_parameter('enable_proximity_pickup', False)
        self.world_name = str(self.get_parameter('world_name').value)
        self.pickup_radius = float(self.get_parameter('pickup_radius').value)
        self.enable_proximity_pickup = bool(
            self.get_parameter('enable_proximity_pickup').value
        )
        self.collected_models: set[str] = set()
        self.ball_positions = dict(INITIAL_BALL_POSITIONS)
        self.result_pub = self.create_publisher(
            String, '/tennis/pickup_result', 10
        )
        self.create_subscription(
            PoseStamped,
            '/tennis/pickup_point',
            self.pickup_callback,
            10,
        )
        self.create_subscription(
            Odometry,
            '/tennis/odom',
            self.odom_callback,
            10,
        )
        self.get_logger().info(
            'Vùng thu bóng sẵn sàng; chỉ nhặt logic, không xóa model Gazebo.'
        )

    def odom_callback(self, message: Odometry) -> None:
        """Delete a ball as soon as the real robot pose enters pickup range."""
        if not self.enable_proximity_pickup:
            return
        robot_x = message.pose.pose.position.x
        robot_y = message.pose.pose.position.y
        nearest = self.nearest_known_ball(robot_x, robot_y)
        if nearest is not None and nearest[1] <= self.pickup_radius:
            self.collect_model(nearest[0])

    def nearest_known_ball(
        self, target_x: float, target_y: float
    ) -> Optional[tuple[str, float]]:
        best: Optional[tuple[str, float]] = None
        for model_name, pose in self.ball_positions.items():
            if model_name in self.collected_models:
                continue
            distance = math.hypot(pose[0] - target_x, pose[1] - target_y)
            if best is None or distance < best[1]:
                best = (model_name, distance)
        return best

    def pickup_callback(self, message: PoseStamped) -> None:
        target_x = message.pose.position.x
        target_y = message.pose.position.y
        nearest = self.find_nearest_ball(target_x, target_y)
        if nearest is None:
            self.get_logger().warning(
                f'Không tìm thấy model bóng gần ({target_x:.2f}, {target_y:.2f}).'
            )
            self.publish_pickup_result(False, '', math.inf)
            return

        model_name, distance = nearest
        if distance > self.pickup_radius:
            self.get_logger().warning(
                f'{model_name} cách điểm nhặt {distance:.2f}m, vượt giới hạn '
                f'{self.pickup_radius:.2f}m; không xóa.'
            )
            self.publish_pickup_result(False, model_name, distance)
            return
        success = self.collect_model(model_name)
        self.publish_pickup_result(success, model_name, distance)

    def publish_pickup_result(
        self, success: bool, model_name: str, distance: float
    ) -> None:
        result = String()
        result.data = (
            f'{"success" if success else "failure"}|{model_name}|{distance}'
        )
        self.result_pub.publish(result)

    def find_nearest_ball(
        self, target_x: float, target_y: float
    ) -> Optional[tuple[str, float]]:
        best: Optional[tuple[str, float]] = None
        for model_name, pose in self.ball_positions.items():
            if model_name in self.collected_models:
                continue
            distance = math.hypot(pose[0] - target_x, pose[1] - target_y)
            if best is None or distance < best[1]:
                best = (model_name, distance)
        return best

    def collect_model(self, model_name: str) -> bool:
        """Mark one visible, non-colliding ball as collected exactly once."""
        if model_name in self.collected_models:
            return True
        self.collected_models.add(model_name)
        self.get_logger().info(
            f'Đã nhặt logic {model_name}; bóng vẫn hiển thị tại chỗ.'
        )
        return True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BallCollectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

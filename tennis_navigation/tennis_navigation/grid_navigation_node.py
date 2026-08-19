from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Dict, List, Optional, Set, Tuple

from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .grid_planner import GridCell, GridPlanner, WorldPoint
from .route_optimizer import solve_open_tsp


@dataclass
class BallTrack:
    track_id: int
    x: float
    y: float
    confidence: float
    last_seen: float
    observations: int = 1
    reached: bool = False


class GridNavigationNode(Node):
    """Zigzag patrol with batched ball pickup and optimized detours.

    The behavior follows five phases:
      PATROL -> TO_BATCH -> PICKUP_WAIT -> RETURN_TO_LANE -> PATROL.

    Ball positions come from ``/tennis/ball_distance`` and are transformed
    into the fixed tennis-world frame using ``/tennis/odom``.
    """

    MODE_PATROL = 'PATROL'
    MODE_TO_BATCH = 'TO_BATCH'
    MODE_PICKUP_WAIT = 'PICKUP_WAIT'
    MODE_RETURN = 'RETURN_TO_LANE'
    MODE_COMPLETE = 'COMPLETE'

    def __init__(self) -> None:
        super().__init__('grid_navigation_node')

        # -------------------------- Grid --------------------------
        self.declare_parameter('grid_resolution', 0.25)
        self.declare_parameter('map_min_x', -9.05)
        self.declare_parameter('map_max_x', 9.20)
        self.declare_parameter('map_min_y', -16.0)
        self.declare_parameter('map_max_y', 0.50)

        # ------------------------- Zigzag -------------------------
        self.declare_parameter('patrol_start_x', -8.55)
        self.declare_parameter('patrol_start_y', -15.50)
        self.declare_parameter('patrol_length_x', 8.0)
        self.declare_parameter('patrol_step_y', 1.0)
        self.declare_parameter('patrol_end_y', -0.50)
        self.declare_parameter('patrol_loop', False)

        # Khoảng cách lớn nhất từ bóng tới đoạn zigzag hiện tại.
        # Giá trị <= 0: tự động dùng patrol_step_y (khoảng cách giữa hai lane).
        self.declare_parameter('max_ball_lane_distance', -1.0)

        # ---------------- Camera / odometry ----------------------
        self.declare_parameter('camera_forward_offset', 0.281)
        self.declare_parameter('odom_relative_to_start', True)
        self.declare_parameter('robot_start_x', -8.55)
        self.declare_parameter('robot_start_y', -15.50)
        self.declare_parameter('robot_start_yaw', 0.0)

        # ------------------------ Tracking ------------------------
        self.declare_parameter('minimum_confidence', 0.40)
        self.declare_parameter('minimum_observations', 1)
        self.declare_parameter('tracking_match_distance', 0.70)
        self.declare_parameter('tracking_smoothing', 0.75)
        self.declare_parameter('track_keep_time', 180.0)
        self.declare_parameter('collected_suppression_distance', 0.75)
        self.declare_parameter('target_deduplication_distance', 0.75)

        # ---------------- Immediate pickup / TSP -----------------
        self.declare_parameter('batch_max_count', 25)
        self.declare_parameter('exact_tsp_limit', 8)
        self.declare_parameter('tsp_local_search_passes', 4)
        self.declare_parameter('pickup_dwell_time', 0.35)
        self.declare_parameter('pickup_result_timeout', 1.0)

        # ------------------------ Controller ----------------------
        # Nhỏ hơn tầm với collector để robot thật sự chạm bóng.
        self.declare_parameter('goal_tolerance', 0.08)
        # Bù sai số ước lượng camera: đi qua điểm dự đoán trước khi xác nhận nhặt.
        self.declare_parameter('pickup_overshoot', 0.25)
        self.declare_parameter('waypoint_tolerance', 0.14)
        self.declare_parameter('max_linear_speed', 0.35)
        self.declare_parameter('max_angular_speed', 0.90)
        self.declare_parameter('max_linear_acceleration', 0.55)
        self.declare_parameter('max_angular_acceleration', 1.80)
        self.declare_parameter('linear_gain', 0.90)
        self.declare_parameter('angular_gain', 1.90)
        self.declare_parameter('rotate_only_angle', 0.60)
        self.declare_parameter('heading_deadband', 0.025)
        self.declare_parameter('odom_timeout', 1.0)
        self.declare_parameter('replan_period', 1.0)
        self.declare_parameter('max_odom_jump', 1.0)

        self.grid_resolution = self._float('grid_resolution')
        self.map_min_x = self._float('map_min_x')
        self.map_max_x = self._float('map_max_x')
        self.map_min_y = self._float('map_min_y')
        self.map_max_y = self._float('map_max_y')

        self.patrol_start_x = self._float('patrol_start_x')
        self.patrol_start_y = self._float('patrol_start_y')
        self.patrol_length_x = self._float('patrol_length_x')
        self.patrol_step_y = self._float('patrol_step_y')
        self.patrol_end_y = self._float('patrol_end_y')
        self.patrol_loop = bool(self.get_parameter('patrol_loop').value)

        configured_lane_distance = self._float('max_ball_lane_distance')
        self.max_ball_lane_distance = (
            self.patrol_step_y/2
            if configured_lane_distance <= 0.0
            else configured_lane_distance
        )

        self.camera_forward_offset = self._float('camera_forward_offset')
        self.odom_relative_to_start = bool(
            self.get_parameter('odom_relative_to_start').value
        )
        self.robot_start_x = self._float('robot_start_x')
        self.robot_start_y = self._float('robot_start_y')
        self.robot_start_yaw = self._float('robot_start_yaw')

        self.minimum_confidence = self._float('minimum_confidence')
        self.minimum_observations = self._int('minimum_observations')
        self.tracking_match_distance = self._float('tracking_match_distance')
        self.tracking_smoothing = self._float('tracking_smoothing')
        self.track_keep_time = self._float('track_keep_time')
        self.collected_suppression_distance = self._float(
            'collected_suppression_distance'
        )
        self.target_deduplication_distance = self._float(
            'target_deduplication_distance'
        )

        self.batch_max_count = self._int('batch_max_count')
        self.exact_tsp_limit = self._int('exact_tsp_limit')
        self.tsp_local_search_passes = self._int(
            'tsp_local_search_passes'
        )
        self.pickup_dwell_time = self._float('pickup_dwell_time')
        self.pickup_result_timeout = self._float('pickup_result_timeout')

        self.goal_tolerance = self._float('goal_tolerance')
        self.pickup_overshoot = self._float('pickup_overshoot')
        self.waypoint_tolerance = self._float('waypoint_tolerance')
        self.max_linear_speed = self._float('max_linear_speed')
        self.max_angular_speed = self._float('max_angular_speed')
        self.max_linear_acceleration = self._float(
            'max_linear_acceleration'
        )
        self.max_angular_acceleration = self._float(
            'max_angular_acceleration'
        )
        self.linear_gain = self._float('linear_gain')
        self.angular_gain = self._float('angular_gain')
        self.rotate_only_angle = self._float('rotate_only_angle')
        self.heading_deadband = self._float('heading_deadband')
        self.odom_timeout = self._float('odom_timeout')
        self.replan_period = self._float('replan_period')
        self.max_odom_jump = self._float('max_odom_jump')

        self._validate_parameters()

        self.occupied_cells: Set[GridCell] = set()
        self.planner = GridPlanner(
            self.grid_resolution,
            self.map_min_x,
            self.map_max_x,
            self.map_min_y,
            self.map_max_y,
            self.occupied_cells,
        )

        # --------------------------- ROS --------------------------
        self.create_subscription(
            String,
            '/tennis/ball_distance',
            self.distance_callback,
            10,
        )
        self.create_subscription(
            Odometry,
            '/tennis/odom',
            self.odom_callback,
            10,
        )
        self.create_subscription(
            String, '/tennis/pickup_result', self.pickup_result_callback, 10
        )

        self.cmd_pub = self.create_publisher(Twist, '/tennis/cmd_vel', 10)
        self.ball_world_pub = self.create_publisher(
            PoseArray, '/tennis/ball_world', 10
        )
        self.path_pub = self.create_publisher(
            Path, '/tennis/navigation_path', 10
        )
        self.patrol_path_pub = self.create_publisher(
            Path, '/tennis/patrol_path', 10
        )
        self.batch_route_pub = self.create_publisher(
            Path, '/tennis/batch_route', 10
        )
        self.target_pub = self.create_publisher(
            PoseStamped, '/tennis/target_ball', 10
        )
        self.pickup_pub = self.create_publisher(
            PoseStamped, '/tennis/pickup_point', 10
        )
        self.resume_pub = self.create_publisher(
            PoseStamped, '/tennis/patrol_resume_point', 10
        )
        self.robot_world_pub = self.create_publisher(
            PoseStamped, '/tennis/robot_world_pose', 10
        )
        self.status_pub = self.create_publisher(
            String, '/tennis/navigation_status', 10
        )
        self.metrics_pub = self.create_publisher(
            String, '/tennis/navigation_metrics', 10
        )

        # -------------------------- State -------------------------
        self.robot_x = self.robot_start_x
        self.robot_y = self.robot_start_y
        self.robot_yaw = self.robot_start_yaw
        self.have_odom = False
        self.last_odom_time = 0.0
        self.previous_odom_world: Optional[WorldPoint] = None

        self.tracks: Dict[int, BallTrack] = {}
        self.next_track_id = 1
        self.collected_points: List[WorldPoint] = []

        self.patrol_waypoints = self.generate_zigzag_waypoints()
        self.patrol_index = 1 if len(self.patrol_waypoints) > 1 else 0

        self.mode = self.MODE_PATROL
        self.batch_track_ids: List[int] = []
        self.batch_index = 0
        self.target_id: Optional[int] = None
        self.pickup_approach_direction: Optional[WorldPoint] = None
        self.pickup_wait_until = 0.0
        self.pickup_pending_id: Optional[int] = None

        self.saved_segment_index = self.patrol_index
        self.saved_segment_progress = 0.0
        self.batch_anchor: Optional[WorldPoint] = None
        self.resume_point: Optional[WorldPoint] = None
        self.batch_started_at_lane_end = False

        self.path_points: List[WorldPoint] = []
        self.path_index = 0
        self.path_goal: Optional[WorldPoint] = None
        self.last_plan_time = 0.0

        self.start_time = time.monotonic()
        self.total_distance = 0.0
        self.distance_since_pickup = 0.0
        self.detour_count = 0
        self.picked_count = 0

        self.last_command = Twist()
        self.last_command_time = time.monotonic()
        self.last_status = ''
        self.last_status_time = 0.0
        self.last_periodic_publish = 0.0

        self.control_timer = self.create_timer(0.05, self.control_loop)
        self.publish_patrol_path()
        self.publish_batch_route()

        self.get_logger().info(
            'Batch navigation ready | '
            f'start=({self.patrol_start_x:.2f}, {self.patrol_start_y:.2f}) | '
            f'rows step={self.patrol_step_y:.2f} m | '
            'pickup=immediate | '
            f'lane limit={self.max_ball_lane_distance:.2f} m'
        )

    def _float(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _int(self, name: str) -> int:
        return int(self.get_parameter(name).value)

    def _validate_parameters(self) -> None:
        if self.patrol_length_x <= 0.0 or self.patrol_step_y <= 0.0:
            raise ValueError('Kích thước zigzag phải lớn hơn 0.')
        if self.patrol_end_y < self.patrol_start_y:
            raise ValueError('patrol_end_y phải >= patrol_start_y.')
        if self.batch_max_count <= 0:
            raise ValueError('Số bóng tối đa phải lớn hơn 0.')
        if self.max_ball_lane_distance <= 0.0:
            raise ValueError('max_ball_lane_distance phải lớn hơn 0.')
        if self.exact_tsp_limit < 1:
            raise ValueError('exact_tsp_limit phải >= 1.')

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def generate_zigzag_waypoints(self) -> List[WorldPoint]:
        left_x = self.patrol_start_x
        right_x = self.patrol_start_x + self.patrol_length_x
        points: List[WorldPoint] = [(left_x, self.patrol_start_y)]

        row = 0
        y = self.patrol_start_y
        while y <= self.patrol_end_y + 1e-9:
            row_end_x = right_x if row % 2 == 0 else left_x
            if math.hypot(points[-1][0] - row_end_x, points[-1][1] - y) > 1e-9:
                points.append((row_end_x, y))

            next_y = y + self.patrol_step_y
            if next_y <= self.patrol_end_y + 1e-9:
                points.append((row_end_x, next_y))
            y = next_y
            row += 1

        return points

    def current_segment(self) -> Optional[Tuple[WorldPoint, WorldPoint]]:
        if self.patrol_index <= 0 or self.patrol_index >= len(self.patrol_waypoints):
            return None
        return (
            self.patrol_waypoints[self.patrol_index - 1],
            self.patrol_waypoints[self.patrol_index],
        )

    @staticmethod
    def segment_projection(
        point: WorldPoint,
        start: WorldPoint,
        end: WorldPoint,
    ) -> Tuple[float, float, WorldPoint]:
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            return 0.0, 0.0, start

        ux = dx / length
        uy = dy / length
        projection = (point[0] - start[0]) * ux + (point[1] - start[1]) * uy
        projection = max(0.0, min(length, projection))
        projected_point = (start[0] + projection * ux, start[1] + projection * uy)
        return projection, length, projected_point

    def distance_to_current_lane(self, x: float, y: float) -> float:
        """Khoảng cách ngắn nhất từ một điểm tới đoạn zigzag hiện tại."""
        segment = self.current_segment()
        if segment is None:
            return math.inf

        start, end = segment
        _, _, projected = self.segment_projection((x, y), start, end)
        return math.hypot(x - projected[0], y - projected[1])

    def ball_is_within_lane_limit(self, x: float, y: float) -> bool:
        return self.distance_to_current_lane(x, y) <= self.max_ball_lane_distance

    def odom_callback(self, msg: Odometry) -> None:
        odom_x = msg.pose.pose.position.x
        odom_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        odom_yaw = self.quaternion_to_yaw(q.x, q.y, q.z, q.w)

        if self.odom_relative_to_start:
            cos_start = math.cos(self.robot_start_yaw)
            sin_start = math.sin(self.robot_start_yaw)
            new_x = self.robot_start_x + cos_start * odom_x - sin_start * odom_y
            new_y = self.robot_start_y + sin_start * odom_x + cos_start * odom_y
            new_yaw = self.normalize_angle(self.robot_start_yaw + odom_yaw)
        else:
            new_x = odom_x
            new_y = odom_y
            new_yaw = odom_yaw

        if self.previous_odom_world is not None:
            movement = math.hypot(
                new_x - self.previous_odom_world[0],
                new_y - self.previous_odom_world[1],
            )
            if movement <= self.max_odom_jump:
                self.total_distance += movement
                self.distance_since_pickup += movement

        self.robot_x = new_x
        self.robot_y = new_y
        self.robot_yaw = new_yaw
        self.previous_odom_world = (new_x, new_y)
        self.have_odom = True
        self.last_odom_time = time.monotonic()
        self.publish_robot_world_pose(msg.header.stamp)

    def distance_callback(self, msg: String) -> None:
        if not self.have_odom or '|' not in msg.data:
            return

        try:
            _, payload = msg.data.split('|', 1)
            detections: List[Tuple[float, float, float]] = []

            for item in payload.split(';'):
                fields = item.strip().split(',')
                if len(fields) != 12:
                    continue

                confidence = float(fields[2])
                x_right_m = float(fields[8]) / 1000.0
                z_forward_m = float(fields[10]) / 1000.0

                if confidence < self.minimum_confidence or z_forward_m <= 0.0:
                    continue

                world = self.camera_to_world(x_right_m, z_forward_m)
                if not self.planner.is_inside_world(*world):
                    continue
                if self.is_near_collected_ball(*world):
                    continue

                # Không tạo track cho bóng nằm quá xa đoạn zigzag hiện tại.
                if not self.ball_is_within_lane_limit(*world):
                    continue

                detections.append((world[0], world[1], confidence))

            if detections:
                self.update_tracks(detections)
                self.publish_ball_world()

        except (ValueError, IndexError) as error:
            self.get_logger().warning(
                f'Không phân tích được /tennis/ball_distance: {error}'
            )

    def camera_to_world(self, x_right_m: float, z_forward_m: float) -> WorldPoint:
        forward = z_forward_m + self.camera_forward_offset
        right = x_right_m
        cos_yaw = math.cos(self.robot_yaw)
        sin_yaw = math.sin(self.robot_yaw)
        return (
            self.robot_x + cos_yaw * forward + sin_yaw * right,
            self.robot_y + sin_yaw * forward - cos_yaw * right,
        )

    def is_near_collected_ball(self, x: float, y: float) -> bool:
        return any(
            math.hypot(x - bx, y - by) <= self.collected_suppression_distance
            for bx, by in self.collected_points
        )

    def update_tracks(self, detections: List[Tuple[float, float, float]]) -> None:
        now = time.monotonic()
        used: Set[int] = set()

        for x, y, confidence in detections:
            best_id: Optional[int] = None
            best_distance = self.tracking_match_distance

            for track_id, track in self.tracks.items():
                if track_id in used or track.reached:
                    continue
                distance = math.hypot(track.x - x, track.y - y)
                if distance < best_distance:
                    best_distance = distance
                    best_id = track_id

            if best_id is None:
                track = BallTrack(self.next_track_id, x, y, confidence, now)
                self.tracks[track.track_id] = track
                used.add(track.track_id)
                self.next_track_id += 1
            else:
                track = self.tracks[best_id]
                # Once navigation commits to a ball, keep its world goal
                # fixed. Bbox / monocular-depth jitter must not move the goal
                # or turn the same physical ball into a second target.
                if best_id != self.target_id:
                    alpha = self.tracking_smoothing
                    track.x = alpha * track.x + (1.0 - alpha) * x
                    track.y = alpha * track.y + (1.0 - alpha) * y
                track.confidence = max(track.confidence, confidence)
                track.last_seen = now
                track.observations += 1
                used.add(best_id)

        expired = [
            track_id
            for track_id, track in self.tracks.items()
            if (
                not track.reached
                and track_id != self.target_id
                and now - track.last_seen > self.track_keep_time
            )
        ]
        for track_id in expired:
            del self.tracks[track_id]

    def known_tracks(self) -> List[BallTrack]:
        # Lọc lại ở bước chọn mục tiêu để robot không đi tới một track đã cũ
        # nhưng hiện nằm xa hơn giới hạn so với đoạn zigzag đang quét.
        return [
            track
            for track in self.tracks.values()
            if (
                not track.reached
                and track.observations >= self.minimum_observations
                and self.ball_is_within_lane_limit(track.x, track.y)
            )
        ]

    def near_tracks(self) -> List[BallTrack]:
        # Giữ API cũ cho map/status; chế độ mới nhặt mọi bóng đã nhìn thấy.
        return self.known_tracks()

    def should_start_batch(self, at_horizontal_lane_end: bool) -> bool:
        del at_horizontal_lane_end
        return bool(self.known_tracks())

    def select_batch_targets(self, force_all_known: bool) -> List[BallTrack]:
        del force_all_known
        candidates = self.known_tracks()
        candidates.sort(
            key=lambda track: math.hypot(
                track.x - self.robot_x,
                track.y - self.robot_y,
            )
        )
        # A single physical ball can produce two tracks when monocular depth
        # shifts as the viewing angle changes.  Collapse spatially overlapping
        # tracks before TSP so one ball is never visited twice.
        selected: List[BallTrack] = []
        for candidate in candidates:
            if any(
                math.hypot(candidate.x - track.x, candidate.y - track.y)
                < self.target_deduplication_distance
                for track in selected
            ):
                continue
            selected.append(candidate)
            if len(selected) >= self.batch_max_count:
                break
        return selected

    def start_batch(self, at_horizontal_lane_end: bool) -> bool:
        segment = self.current_segment()
        if segment is None:
            return False

        targets = self.select_batch_targets(at_horizontal_lane_end)
        if not targets:
            return False

        start, end = segment
        progress, segment_length, _ = self.segment_projection(
            (self.robot_x, self.robot_y), start, end
        )
        self.saved_segment_index = self.patrol_index
        self.saved_segment_progress = progress
        self.batch_started_at_lane_end = at_horizontal_lane_end

        centroid = (
            sum(track.x for track in targets) / len(targets),
            sum(track.y for track in targets) / len(targets),
        )
        centroid_progress, _, _ = self.segment_projection(centroid, start, end)
        anchor_progress = max(progress, centroid_progress)
        if at_horizontal_lane_end:
            anchor_progress = segment_length

        dx = end[0] - start[0]
        dy = end[1] - start[1]
        if segment_length > 1e-9:
            ux, uy = dx / segment_length, dy / segment_length
            anchor = (
                start[0] + anchor_progress * ux,
                start[1] + anchor_progress * uy,
            )
        else:
            anchor = end
        self.batch_anchor = anchor

        points = [(track.x, track.y) for track in targets]
        order = solve_open_tsp(
            (self.robot_x, self.robot_y),
            points,
            exact_limit=self.exact_tsp_limit,
            end=anchor,
            max_local_search_passes=self.tsp_local_search_passes,
        )

        self.batch_track_ids = [targets[index].track_id for index in order]
        self.batch_index = 0
        self.target_id = self.batch_track_ids[0]
        self.pickup_approach_direction = None
        self.mode = self.MODE_TO_BATCH
        self.detour_count += 1
        self.clear_active_path()
        self.publish_batch_route()
        self.publish_target_by_id()
        self.publish_status(
            f'DETOUR #{self.detour_count}: gom {len(self.batch_track_ids)} bóng; '
            f'anchor lane=({anchor[0]:.2f}, {anchor[1]:.2f}).',
            force=True,
        )
        return True

    def finish_current_ball(self) -> None:
        if self.target_id is None:
            self.advance_batch_or_return()
            return

        target = self.tracks.get(self.target_id)
        if target is not None and not target.reached:
            pickup = PoseStamped()
            pickup.header.stamp = self.get_clock().now().to_msg()
            pickup.header.frame_id = 'tennis_world'
            # Gửi vị trí thật của xe, không gửi tọa độ bóng ước lượng.
            # Collector chỉ xóa nếu một model Gazebo thực sự ở trong tầm chạm.
            pickup.pose.position.x = self.robot_x
            pickup.pose.position.y = self.robot_y
            pickup.pose.orientation.w = 1.0
            self.pickup_pending_id = self.target_id
            self.pickup_pub.publish(pickup)
        else:
            self.advance_batch_or_return()
            return

        self.clear_active_path()
        self.mode = self.MODE_PICKUP_WAIT
        # Không chờ collector vô hạn nếu bản tin phản hồi bị mất.
        self.pickup_wait_until = time.monotonic() + self.pickup_result_timeout
        self.publish_stop(immediate=True)
        self.publish_status(
            'Đang chờ collector xác nhận model bóng thật.',
            force=True,
        )

    def pickup_result_callback(self, message: String) -> None:
        if self.pickup_pending_id is None:
            return
        self.finish_pickup_attempt(message.data.startswith('success|'))

    def finish_pickup_attempt(self, success: bool) -> None:
        """Complete one pickup attempt and always let navigation continue."""
        if self.pickup_pending_id is None:
            return
        target = self.tracks.get(self.pickup_pending_id)
        if target is not None:
            target.reached = True
            # Suppress this measurement whether it was a real pickup or a
            # rejected phantom track; a real ball farther than the collector
            # radius remains outside this suppression neighbourhood.
            self.collected_points.append((target.x, target.y))
            if success:
                # Also remember the pose where the collector physically
                # confirmed contact. This covers depth-induced target error
                # without using one oversized suppression radius that could
                # hide a different nearby ball.
                self.collected_points.append((self.robot_x, self.robot_y))
                self.picked_count += 1

        self.clear_target()
        self.clear_active_path()
        self.batch_index += 1
        self.target_id = None
        self.pickup_pending_id = None
        self.pickup_approach_direction = None
        self.mode = self.MODE_PICKUP_WAIT
        self.pickup_wait_until = time.monotonic() + self.pickup_dwell_time
        self.publish_ball_world()
        outcome = 'Đã xác nhận lấy bóng' if success else 'Loại track giả'
        self.publish_status(
            f'{outcome}; tổng bóng thật={self.picked_count}.', force=True
        )

    def advance_batch_or_return(self) -> None:
        while self.batch_index < len(self.batch_track_ids):
            track_id = self.batch_track_ids[self.batch_index]
            track = self.tracks.get(track_id)
            if track is not None and not track.reached:
                self.target_id = track_id
                self.pickup_approach_direction = None
                self.mode = self.MODE_TO_BATCH
                self.publish_target_by_id()
                return
            self.batch_index += 1

        self.prepare_return_to_lane()

    def prepare_return_to_lane(self) -> None:
        if (
            self.saved_segment_index <= 0
            or self.saved_segment_index >= len(self.patrol_waypoints)
        ):
            self.mode = self.MODE_COMPLETE
            return

        start = self.patrol_waypoints[self.saved_segment_index - 1]
        end = self.patrol_waypoints[self.saved_segment_index]
        projection, segment_length, _ = self.segment_projection(
            (self.robot_x, self.robot_y), start, end
        )
        resume_progress = max(projection, self.saved_segment_progress)
        if self.batch_started_at_lane_end:
            resume_progress = segment_length

        dx = end[0] - start[0]
        dy = end[1] - start[1]
        if segment_length > 1e-9:
            self.resume_point = (
                start[0] + resume_progress * dx / segment_length,
                start[1] + resume_progress * dy / segment_length,
            )
        else:
            self.resume_point = end

        self.mode = self.MODE_RETURN
        self.clear_active_path()
        self.publish_resume_point()
        self.publish_status(
            'Hết batch; quay vuông góc về lane, không lùi sau điểm đã quét.',
            force=True,
        )

    def control_loop(self) -> None:
        now = time.monotonic()
        if now - self.last_periodic_publish >= 1.0:
            self.publish_patrol_path()
            self.publish_ball_world()
            self.publish_metrics()
            self.last_periodic_publish = now

        if not self.have_odom:
            self.publish_stop(immediate=True)
            return
        if now - self.last_odom_time > self.odom_timeout:
            self.publish_stop(immediate=True)
            self.publish_status('Mất odometry; xe đã dừng an toàn.', force=True)
            return

        if self.mode == self.MODE_COMPLETE:
            self.publish_stop(immediate=True)
            return
        if self.mode == self.MODE_PATROL:
            self.control_patrol(now)
        elif self.mode == self.MODE_TO_BATCH:
            self.control_to_batch(now)
        elif self.mode == self.MODE_PICKUP_WAIT:
            self.publish_stop(immediate=True)
            if now >= self.pickup_wait_until:
                if self.pickup_pending_id is not None:
                    self.get_logger().warning(
                        'Collector không phản hồi đúng hạn; bỏ track và tiếp tục.'
                    )
                    self.finish_pickup_attempt(False)
                else:
                    self.advance_batch_or_return()
        elif self.mode == self.MODE_RETURN:
            self.control_return(now)
        else:
            self.publish_stop(immediate=True)

    def control_patrol(self, now: float) -> None:
        if self.patrol_index >= len(self.patrol_waypoints):
            if self.patrol_loop:
                # Một tọa độ monocular cũ có thể lệch sang quả bóng bên cạnh.
                # Không mang các track đã reached / vùng suppression sang lượt
                # quét mới, nếu không bóng thật bị che ở lượt trước sẽ không
                # bao giờ được tạo track lại. picked_count vẫn được giữ nguyên
                # và collector vẫn là nơi duy nhất xác nhận một lần nhặt.
                self.tracks.clear()
                self.collected_points.clear()
                self.next_track_id = 1
                self.patrol_index = 1 if len(self.patrol_waypoints) > 1 else 0
            else:
                self.mode = self.MODE_COMPLETE
                self.clear_active_path()
                self.publish_stop(immediate=True)
                self.publish_status('Đã hoàn thành toàn bộ zigzag.', force=True)
                return

        segment = self.current_segment()
        if segment is None:
            self.mode = self.MODE_COMPLETE
            return
        start, end = segment
        horizontal = abs(end[1] - start[1]) < 1e-9
        distance_to_end = math.hypot(end[0] - self.robot_x, end[1] - self.robot_y)

        if distance_to_end <= self.waypoint_tolerance:
            # Chỉ lane ngang mới bắt buộc vét hết bóng đã biết.
            if horizontal and self.should_start_batch(True):
                if self.start_batch(True):
                    return
            self.patrol_index += 1
            self.clear_active_path()
            return

        if self.should_start_batch(False) and self.start_batch(False):
            return

        self.navigate_to_goal(end, now, f'lane W{self.patrol_index}')
        near_count = len(self.near_tracks())
        segment_type = 'LANE' if horizontal else 'CONNECTOR'
        self.publish_status(
            f'PATROL {segment_type} W{self.patrol_index}/'
            f'{len(self.patrol_waypoints)-1} | gần={near_count} | '
            f'chờ={self.distance_since_pickup:.1f}m'
        )

    def control_to_batch(self, now: float) -> None:
        if self.target_id is None:
            self.advance_batch_or_return()
            return

        target = self.tracks.get(self.target_id)
        if target is None or target.reached:
            self.batch_index += 1
            self.target_id = None
            self.pickup_approach_direction = None
            self.advance_batch_or_return()
            return

        # Freeze the approach direction for this target. Recomputing it after
        # crossing the estimated ball position flips the goal by 180 degrees
        # and makes the robot rotate forever around the ball.
        if self.pickup_approach_direction is None:
            target_distance = math.hypot(
                target.x - self.robot_x, target.y - self.robot_y
            )
            if target_distance > 1.0e-6:
                self.pickup_approach_direction = (
                    (target.x - self.robot_x) / target_distance,
                    (target.y - self.robot_y) / target_distance,
                )
            else:
                self.pickup_approach_direction = (
                    math.cos(self.robot_yaw), math.sin(self.robot_yaw)
                )
        approach_x, approach_y = self.pickup_approach_direction
        goal = (
            target.x + approach_x * self.pickup_overshoot,
            target.y + approach_y * self.pickup_overshoot,
        )
        distance = math.hypot(goal[0] - self.robot_x, goal[1] - self.robot_y)
        if distance <= self.goal_tolerance:
            self.finish_current_ball()
            return

        self.navigate_to_goal(goal, now, f'bóng B{target.track_id}')
        self.publish_target_by_id()
        self.publish_status(
            f'TO_BATCH {self.batch_index + 1}/{len(self.batch_track_ids)} '
            f'B{target.track_id} | còn {distance:.2f}m'
        )

    def control_return(self, now: float) -> None:
        if self.resume_point is None:
            self.prepare_return_to_lane()
            return

        distance = math.hypot(
            self.resume_point[0] - self.robot_x,
            self.resume_point[1] - self.robot_y,
        )
        if distance <= self.waypoint_tolerance:
            self.patrol_index = self.saved_segment_index
            self.mode = self.MODE_PATROL
            self.distance_since_pickup = 0.0
            self.batch_track_ids = []
            self.batch_index = 0
            self.target_id = None
            self.pickup_approach_direction = None
            self.batch_anchor = None
            self.resume_point = None
            self.clear_active_path()
            self.clear_target()
            self.clear_resume_point()
            self.publish_batch_route()
            self.publish_status('Đã về lane; tiếp tục phần chưa quét.', force=True)
            return

        self.navigate_to_goal(self.resume_point, now, 'điểm trở lại lane')
        self.publish_resume_point()
        self.publish_status(f'RETURN_TO_LANE | còn {distance:.2f}m')

    def navigate_to_goal(self, goal: WorldPoint, now: float, label: str) -> None:
        goal_changed = (
            self.path_goal is None
            or math.hypot(self.path_goal[0] - goal[0], self.path_goal[1] - goal[1])
            > self.grid_resolution
        )
        need_replan = (
            not self.path_points
            or goal_changed
            or now - self.last_plan_time >= self.replan_period
        )

        if need_replan:
            planned = self.planner.plan_world((self.robot_x, self.robot_y), goal)
            if not planned:
                self.clear_active_path()
                self.publish_stop(immediate=True)
                self.publish_status(f'Không tìm được đường tới {label}.', force=True)
                return
            self.path_points = planned
            self.path_index = 1 if len(planned) > 1 else 0
            self.path_goal = goal
            self.last_plan_time = now
            self.publish_path()

        while self.path_index < len(self.path_points):
            waypoint = self.path_points[self.path_index]
            distance = math.hypot(
                waypoint[0] - self.robot_x,
                waypoint[1] - self.robot_y,
            )
            if distance > self.waypoint_tolerance:
                break
            self.path_index += 1

        waypoint = (
            goal
            if self.path_index >= len(self.path_points)
            else self.path_points[self.path_index]
        )
        self.drive_to_waypoint(waypoint)

    def drive_to_waypoint(self, waypoint: WorldPoint) -> None:
        dx = waypoint[0] - self.robot_x
        dy = waypoint[1] - self.robot_y
        distance = math.hypot(dx, dy)
        desired_yaw = math.atan2(dy, dx)
        heading_error = self.normalize_angle(desired_yaw - self.robot_yaw)

        desired = Twist()
        if abs(heading_error) > self.heading_deadband:
            desired.angular.z = self.clamp(
                self.angular_gain * heading_error,
                -self.max_angular_speed,
                self.max_angular_speed,
            )

        if abs(heading_error) < self.rotate_only_angle:
            # Slow down aggressively while steering.  cos(error) remains
            # close to one for moderate errors and made the robot cut turns
            # at high speed.  This linear scale reaches zero at the
            # rotate-only threshold, so left and right turns stay symmetric.
            heading_scale = max(
                0.0,
                1.0 - abs(heading_error) / self.rotate_only_angle,
            )
            desired.linear.x = min(
                self.max_linear_speed,
                self.linear_gain * distance,
            ) * heading_scale
        else:
            desired.linear.x = 0.0

        self.publish_command(desired)

    def publish_command(self, desired: Twist) -> None:
        now = time.monotonic()
        dt = max(1e-3, min(0.20, now - self.last_command_time))
        command = Twist()
        command.linear.x = self.move_towards(
            self.last_command.linear.x,
            desired.linear.x,
            self.max_linear_acceleration * dt,
        )
        command.angular.z = self.move_towards(
            self.last_command.angular.z,
            desired.angular.z,
            self.max_angular_acceleration * dt,
        )
        self.cmd_pub.publish(command)
        self.last_command = command
        self.last_command_time = now

    def publish_stop(self, immediate: bool = False) -> None:
        if immediate:
            command = Twist()
            self.cmd_pub.publish(command)
            self.last_command = command
            self.last_command_time = time.monotonic()
        else:
            self.publish_command(Twist())

    @staticmethod
    def move_towards(current: float, target: float, maximum_delta: float) -> float:
        if target > current:
            return min(target, current + maximum_delta)
        return max(target, current - maximum_delta)

    @staticmethod
    def clamp(value: float, minimum: float, maximum: float) -> float:
        return max(minimum, min(maximum, value))

    def clear_active_path(self) -> None:
        self.path_points = []
        self.path_index = 0
        self.path_goal = None
        self.last_plan_time = 0.0
        self.publish_path()

    def publish_robot_world_pose(self, stamp) -> None:
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'tennis_world'
        msg.pose.position.x = self.robot_x
        msg.pose.position.y = self.robot_y
        msg.pose.orientation.z = math.sin(self.robot_yaw / 2.0)
        msg.pose.orientation.w = math.cos(self.robot_yaw / 2.0)
        self.robot_world_pub.publish(msg)

    def publish_ball_world(self) -> None:
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'
        for track_id in sorted(self.tracks):
            track = self.tracks[track_id]
            if track.reached or track.observations < self.minimum_observations:
                continue
            pose = Pose()
            pose.position.x = track.x
            pose.position.y = track.y
            pose.position.z = 0.0335
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.ball_world_pub.publish(msg)

    def publish_path_message(self, publisher, points: List[WorldPoint]) -> None:
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        publisher.publish(msg)

    def publish_path(self) -> None:
        self.publish_path_message(self.path_pub, self.path_points)

    def publish_patrol_path(self) -> None:
        self.publish_path_message(self.patrol_path_pub, self.patrol_waypoints)

    def publish_batch_route(self) -> None:
        points: List[WorldPoint] = []
        if self.batch_track_ids:
            points.append((self.robot_x, self.robot_y))
            for track_id in self.batch_track_ids:
                track = self.tracks.get(track_id)
                if track is not None and not track.reached:
                    points.append((track.x, track.y))
            if self.batch_anchor is not None:
                points.append(self.batch_anchor)
        self.publish_path_message(self.batch_route_pub, points)

    def publish_target_by_id(self) -> None:
        if self.target_id is None:
            self.clear_target()
            return
        target = self.tracks.get(self.target_id)
        if target is None:
            self.clear_target()
            return
        self.publish_point(self.target_pub, (target.x, target.y), 0.0335)

    def publish_resume_point(self) -> None:
        if self.resume_point is None:
            self.clear_resume_point()
        else:
            self.publish_point(self.resume_pub, self.resume_point, 0.0)

    def publish_point(self, publisher, point: WorldPoint, z: float) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'
        msg.pose.position.x = point[0]
        msg.pose.position.y = point[1]
        msg.pose.position.z = z
        msg.pose.orientation.w = 1.0
        publisher.publish(msg)

    def publish_nan_point(self, publisher) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'
        msg.pose.position.x = float('nan')
        msg.pose.position.y = float('nan')
        msg.pose.orientation.w = 1.0
        publisher.publish(msg)

    def clear_target(self) -> None:
        self.publish_nan_point(self.target_pub)

    def clear_resume_point(self) -> None:
        self.publish_nan_point(self.resume_pub)

    def publish_status(self, text: str, force: bool = False) -> None:
        now = time.monotonic()
        if not force and text == self.last_status and now - self.last_status_time < 1.0:
            return
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self.last_status = text
        self.last_status_time = now

    def publish_metrics(self) -> None:
        elapsed = time.monotonic() - self.start_time
        msg = String()
        msg.data = (
            f'distance={self.total_distance:.2f}m; '
            f'elapsed={elapsed:.1f}s; '
            f'detours={self.detour_count}; '
            f'picked={self.picked_count}; '
            f'known={len(self.known_tracks())}; '
            f'mode={self.mode}'
        )
        self.metrics_pub.publish(msg)

    def destroy_node(self) -> bool:
        if rclpy.ok():
            for _ in range(3):
                self.publish_stop(immediate=True)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GridNavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Navigation dừng bằng Ctrl+C.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

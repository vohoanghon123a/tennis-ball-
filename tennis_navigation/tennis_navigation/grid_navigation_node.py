import heapq
import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String


GridCell = Tuple[int, int]
WorldPoint = Tuple[float, float]


@dataclass
class BallTrack:
    track_id: int
    x: float
    y: float
    confidence: float
    last_seen: float
    reached: bool = False


class GridNavigationNode(Node):
    """
    Điều khiển xe theo quỹ đạo zigzag và tạm rời quỹ đạo để lấy bóng.

    Trạng thái:
        PATROL          : đi theo quỹ đạo zigzag.
        TO_BALL         : đi tới bóng vừa phát hiện.
        BALL_WAIT       : dừng ngắn sau khi lấy bóng để chờ bóng khác.
        RETURN_TO_ROUTE : quay lại điểm quỹ đạo gần điểm đã lưu.
        COMPLETE        : hoàn thành toàn bộ quỹ đạo.

    Input:
        /tennis/ball_distance : std_msgs/String
        /tennis/odom          : nav_msgs/Odometry

    Output:
        /tennis/cmd_vel             : geometry_msgs/Twist
        /tennis/ball_world          : geometry_msgs/PoseArray
        /tennis/navigation_path     : nav_msgs/Path
        /tennis/patrol_path         : nav_msgs/Path
        /tennis/target_ball         : geometry_msgs/PoseStamped
        /tennis/patrol_resume_point : geometry_msgs/PoseStamped
        /tennis/robot_world_pose    : geometry_msgs/PoseStamped
        /tennis/navigation_status   : std_msgs/String
    """

    MODE_PATROL = 'PATROL'
    MODE_TO_BALL = 'TO_BALL'
    MODE_BALL_WAIT = 'BALL_WAIT'
    MODE_RETURN = 'RETURN_TO_ROUTE'
    MODE_COMPLETE = 'COMPLETE'

    def __init__(self) -> None:
        super().__init__('grid_navigation_node')

        # --------------------------- Grid ---------------------------
        self.declare_parameter('grid_resolution', 0.25)
        self.declare_parameter('map_min_x', -9.05)
        self.declare_parameter('map_max_x', 9.20)
        self.declare_parameter('map_min_y', -16.0)
        self.declare_parameter('map_max_y', 0.50)

        # -------------------------- Zigzag --------------------------
        self.declare_parameter('patrol_start_x', -8.55)
        self.declare_parameter('patrol_start_y', -15.50)
        self.declare_parameter('patrol_length_x', 8.0)
        self.declare_parameter('patrol_step_y', 1.0)
        self.declare_parameter('patrol_end_y', -0.50)
        self.declare_parameter('patrol_loop', False)
        self.declare_parameter('resume_search_back', 1)
        self.declare_parameter('resume_search_ahead', 8)

        # Tâm camera nằm trước tâm chassis.
        self.declare_parameter('camera_forward_offset', 0.281)

        # Pose robot thật trong world. Gazebo DiffDrive thường xuất odom
        # tương đối từ (0, 0, 0), vì vậy cần cộng pose spawn này.
        self.declare_parameter('odom_relative_to_start', True)
        self.declare_parameter('robot_start_x', -8.55)
        self.declare_parameter('robot_start_y', -15.50)
        self.declare_parameter('robot_start_yaw', 0.0)

        # ------------------------- Tracking -------------------------
        self.declare_parameter('minimum_confidence', 0.40)
        self.declare_parameter('tracking_match_distance', 0.75)
        self.declare_parameter('tracking_smoothing', 0.70)
        self.declare_parameter('track_keep_time', 30.0)
        self.declare_parameter('ball_detection_freshness', 1.50)
        self.declare_parameter('ball_trigger_distance', 4.0)
        self.declare_parameter('collected_suppression_distance', 0.80)
        self.declare_parameter('ball_search_wait', 1.0)

        # ------------------------- Controller -----------------------
        self.declare_parameter('goal_tolerance', 0.40)
        self.declare_parameter('waypoint_tolerance', 0.18)
        self.declare_parameter('max_linear_speed', 0.35)
        self.declare_parameter('max_angular_speed', 0.90)
        self.declare_parameter('linear_gain', 0.80)
        self.declare_parameter('angular_gain', 1.80)
        self.declare_parameter('rotate_only_angle', 0.75)
        self.declare_parameter('odom_timeout', 1.0)
        self.declare_parameter('replan_period', 1.0)

        self.grid_resolution = self._param_float('grid_resolution')
        self.map_min_x = self._param_float('map_min_x')
        self.map_max_x = self._param_float('map_max_x')
        self.map_min_y = self._param_float('map_min_y')
        self.map_max_y = self._param_float('map_max_y')

        self.patrol_start_x = self._param_float('patrol_start_x')
        self.patrol_start_y = self._param_float('patrol_start_y')
        self.patrol_length_x = self._param_float('patrol_length_x')
        self.patrol_step_y = self._param_float('patrol_step_y')
        self.patrol_end_y = self._param_float('patrol_end_y')
        self.patrol_loop = bool(self.get_parameter('patrol_loop').value)
        self.resume_search_back = int(
            self.get_parameter('resume_search_back').value
        )
        self.resume_search_ahead = int(
            self.get_parameter('resume_search_ahead').value
        )

        self.camera_forward_offset = self._param_float(
            'camera_forward_offset'
        )
        self.odom_relative_to_start = bool(
            self.get_parameter('odom_relative_to_start').value
        )
        self.robot_start_x = self._param_float('robot_start_x')
        self.robot_start_y = self._param_float('robot_start_y')
        self.robot_start_yaw = self._param_float('robot_start_yaw')

        self.minimum_confidence = self._param_float(
            'minimum_confidence'
        )
        self.tracking_match_distance = self._param_float(
            'tracking_match_distance'
        )
        self.tracking_smoothing = self._param_float(
            'tracking_smoothing'
        )
        self.track_keep_time = self._param_float('track_keep_time')
        self.ball_detection_freshness = self._param_float(
            'ball_detection_freshness'
        )
        self.ball_trigger_distance = self._param_float(
            'ball_trigger_distance'
        )
        self.collected_suppression_distance = self._param_float(
            'collected_suppression_distance'
        )
        self.ball_search_wait = self._param_float('ball_search_wait')

        self.goal_tolerance = self._param_float('goal_tolerance')
        self.waypoint_tolerance = self._param_float(
            'waypoint_tolerance'
        )
        self.max_linear_speed = self._param_float(
            'max_linear_speed'
        )
        self.max_angular_speed = self._param_float(
            'max_angular_speed'
        )
        self.linear_gain = self._param_float('linear_gain')
        self.angular_gain = self._param_float('angular_gain')
        self.rotate_only_angle = self._param_float(
            'rotate_only_angle'
        )
        self.odom_timeout = self._param_float('odom_timeout')
        self.replan_period = self._param_float('replan_period')

        self._validate_parameters()

        # ---------------------------- ROS ---------------------------
        self.distance_sub = self.create_subscription(
            String,
            '/tennis/ball_distance',
            self.distance_callback,
            10,
        )
        self.odom_sub = self.create_subscription(
            Odometry,
            '/tennis/odom',
            self.odom_callback,
            10,
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/tennis/cmd_vel',
            10,
        )
        self.ball_world_pub = self.create_publisher(
            PoseArray,
            '/tennis/ball_world',
            10,
        )
        self.path_pub = self.create_publisher(
            Path,
            '/tennis/navigation_path',
            10,
        )
        self.patrol_path_pub = self.create_publisher(
            Path,
            '/tennis/patrol_path',
            10,
        )
        self.target_pub = self.create_publisher(
            PoseStamped,
            '/tennis/target_ball',
            10,
        )
        self.resume_pub = self.create_publisher(
            PoseStamped,
            '/tennis/patrol_resume_point',
            10,
        )
        self.status_pub = self.create_publisher(
            String,
            '/tennis/navigation_status',
            10,
        )
        self.robot_world_pub = self.create_publisher(
            PoseStamped,
            '/tennis/robot_world_pose',
            10,
        )

        # -------------------------- State ---------------------------
        self.robot_x = self.robot_start_x
        self.robot_y = self.robot_start_y
        self.robot_yaw = self.robot_start_yaw
        self.have_odom = False
        self.last_odom_time = 0.0

        self.tracks: Dict[int, BallTrack] = {}
        self.next_track_id = 1
        self.target_id: Optional[int] = None
        self.collected_points: List[WorldPoint] = []

        self.patrol_waypoints = self.generate_zigzag_waypoints()
        self.patrol_index = 1 if len(self.patrol_waypoints) > 1 else 0
        self.saved_patrol_index = self.patrol_index
        self.resume_patrol_index = self.patrol_index

        self.mode = self.MODE_PATROL
        self.ball_wait_until = 0.0

        self.path_points: List[WorldPoint] = []
        self.path_index = 0
        self.path_goal: Optional[WorldPoint] = None
        self.last_plan_time = 0.0
        self.last_patrol_publish_time = 0.0

        # Có thể thêm obstacle cell vào đây sau này.
        self.occupied_cells: Set[GridCell] = set()

        self.control_timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            'Zigzag navigation ready | '
            f'start=({self.patrol_start_x:.2f}, '
            f'{self.patrol_start_y:.2f}) m | '
            f'X length={self.patrol_length_x:.2f} m | '
            f'Y step={self.patrol_step_y:.2f} m | '
            f'waypoints={len(self.patrol_waypoints)}'
        )

    def _param_float(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _validate_parameters(self) -> None:
        if self.grid_resolution <= 0.0:
            raise ValueError('grid_resolution phải lớn hơn 0.')
        if self.map_min_x >= self.map_max_x:
            raise ValueError('map_min_x phải nhỏ hơn map_max_x.')
        if self.map_min_y >= self.map_max_y:
            raise ValueError('map_min_y phải nhỏ hơn map_max_y.')
        if self.patrol_length_x <= 0.0:
            raise ValueError('patrol_length_x phải lớn hơn 0.')
        if self.patrol_step_y <= 0.0:
            raise ValueError('patrol_step_y phải lớn hơn 0.')
        if self.patrol_end_y < self.patrol_start_y:
            raise ValueError(
                'patrol_end_y phải lớn hơn hoặc bằng patrol_start_y.'
            )

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def generate_zigzag_waypoints(self) -> List[WorldPoint]:
        """
        Ví dụ:
            (-8.55, -15.5) -> (-0.55, -15.5)
            -> (-0.55, -14.5) -> (-8.55, -14.5)
            -> (-8.55, -13.5) -> ...
        """
        left_x = self.patrol_start_x
        right_x = self.patrol_start_x + self.patrol_length_x

        waypoints: List[WorldPoint] = [
            (self.patrol_start_x, self.patrol_start_y)
        ]

        row = 0
        y = self.patrol_start_y
        current_x = left_x

        while y <= self.patrol_end_y + 1e-9:
            row_end_x = right_x if row % 2 == 0 else left_x

            if math.hypot(
                waypoints[-1][0] - row_end_x,
                waypoints[-1][1] - y,
            ) > 1e-9:
                waypoints.append((row_end_x, y))

            next_y = y + self.patrol_step_y
            if next_y <= self.patrol_end_y + 1e-9:
                waypoints.append((row_end_x, next_y))

            current_x = row_end_x
            y = next_y
            row += 1

        # Biến được giữ để code dễ đọc và tránh cảnh báo từ linter.
        _ = current_x
        return waypoints

    def odom_callback(self, msg: Odometry) -> None:
        odom_x = msg.pose.pose.position.x
        odom_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        odom_yaw = self.quaternion_to_yaw(q.x, q.y, q.z, q.w)

        if self.odom_relative_to_start:
            cos_start = math.cos(self.robot_start_yaw)
            sin_start = math.sin(self.robot_start_yaw)

            self.robot_x = (
                self.robot_start_x
                + cos_start * odom_x
                - sin_start * odom_y
            )
            self.robot_y = (
                self.robot_start_y
                + sin_start * odom_x
                + cos_start * odom_y
            )
            self.robot_yaw = self.normalize_angle(
                self.robot_start_yaw + odom_yaw
            )
        else:
            self.robot_x = odom_x
            self.robot_y = odom_y
            self.robot_yaw = odom_yaw

        self.have_odom = True
        self.last_odom_time = time.monotonic()
        self.publish_robot_world_pose(msg.header.stamp)

    def distance_callback(self, msg: String) -> None:
        """
        Format từ DistanceNode:
        frame_id|cx,cy,conf,x1,y1,x2,y2,box_px,x_mm,y_mm,z_mm,r_mm;...

        x_mm: lệch sang phải camera.
        z_mm: khoảng cách phía trước camera.
        """
        if not self.have_odom:
            return

        try:
            if '|' not in msg.data:
                return

            _, balls_part = msg.data.split('|', 1)
            detections: List[Tuple[float, float, float]] = []

            for item in balls_part.split(';'):
                fields = item.strip().split(',')
                if len(fields) != 12:
                    continue

                confidence = float(fields[2])
                x_right_m = float(fields[8]) / 1000.0
                z_forward_m = float(fields[10]) / 1000.0

                if confidence < self.minimum_confidence:
                    continue
                if z_forward_m <= 0.0:
                    continue

                world_x, world_y = self.camera_to_world(
                    x_right_m,
                    z_forward_m,
                )

                if not self.is_inside_world(world_x, world_y):
                    continue
                if self.is_near_collected_ball(world_x, world_y):
                    continue

                detections.append((world_x, world_y, confidence))

            if detections:
                self.update_tracks(detections)
                self.publish_ball_world()

        except (ValueError, IndexError) as error:
            self.get_logger().warning(
                f'Không phân tích được /tennis/ball_distance: {error}'
            )

    def camera_to_world(
        self,
        x_right_m: float,
        z_forward_m: float,
    ) -> WorldPoint:
        forward = z_forward_m + self.camera_forward_offset
        right = x_right_m

        cos_yaw = math.cos(self.robot_yaw)
        sin_yaw = math.sin(self.robot_yaw)

        world_x = (
            self.robot_x
            + cos_yaw * forward
            + sin_yaw * right
        )
        world_y = (
            self.robot_y
            + sin_yaw * forward
            - cos_yaw * right
        )
        return world_x, world_y

    def is_near_collected_ball(self, x: float, y: float) -> bool:
        return any(
            math.hypot(x - bx, y - by)
            <= self.collected_suppression_distance
            for bx, by in self.collected_points
        )

    def update_tracks(
        self,
        detections: List[Tuple[float, float, float]],
    ) -> None:
        now = time.monotonic()
        used_track_ids: Set[int] = set()

        for det_x, det_y, confidence in detections:
            best_id: Optional[int] = None
            best_distance = self.tracking_match_distance

            for track_id, track in self.tracks.items():
                if track_id in used_track_ids or track.reached:
                    continue

                distance = math.hypot(track.x - det_x, track.y - det_y)
                if distance < best_distance:
                    best_distance = distance
                    best_id = track_id

            if best_id is None:
                track = BallTrack(
                    track_id=self.next_track_id,
                    x=det_x,
                    y=det_y,
                    confidence=confidence,
                    last_seen=now,
                )
                self.tracks[track.track_id] = track
                used_track_ids.add(track.track_id)
                self.next_track_id += 1
                continue

            track = self.tracks[best_id]
            alpha = self.tracking_smoothing
            track.x = alpha * track.x + (1.0 - alpha) * det_x
            track.y = alpha * track.y + (1.0 - alpha) * det_y
            track.confidence = max(track.confidence, confidence)
            track.last_seen = now
            used_track_ids.add(best_id)

        expired_ids = [
            track_id
            for track_id, track in self.tracks.items()
            if (
                not track.reached
                and track_id != self.target_id
                and now - track.last_seen > self.track_keep_time
            )
        ]
        for track_id in expired_ids:
            del self.tracks[track_id]

    def fresh_ball_candidates(self) -> List[BallTrack]:
        now = time.monotonic()
        result: List[BallTrack] = []

        for track in self.tracks.values():
            if track.reached:
                continue
            if now - track.last_seen > self.ball_detection_freshness:
                continue

            distance = math.hypot(
                track.x - self.robot_x,
                track.y - self.robot_y,
            )
            if distance <= self.ball_trigger_distance:
                result.append(track)

        return result

    def try_start_ball_intercept(self) -> bool:
        candidates = self.fresh_ball_candidates()
        if not candidates:
            return False

        target = min(
            candidates,
            key=lambda item: math.hypot(
                item.x - self.robot_x,
                item.y - self.robot_y,
            ),
        )

        # Chỉ lưu điểm quỹ đạo gốc khi rời PATROL lần đầu.
        # Nếu phát hiện thêm bóng trong lúc RETURN, vẫn quay về vùng đã lưu.
        if self.mode == self.MODE_PATROL:
            self.saved_patrol_index = self.patrol_index

        self.target_id = target.track_id
        self.mode = self.MODE_TO_BALL
        self.clear_active_path()
        self.publish_target(target)
        self.publish_status(
            f'Phát hiện B{target.track_id}; tạm rời zigzag để lấy bóng.'
        )
        self.get_logger().info(
            f'Rời quỹ đạo tại waypoint {self.saved_patrol_index} '
            f'để tới B{target.track_id} '
            f'({target.x:.2f}, {target.y:.2f}) m.'
        )
        return True

    def finish_ball_pickup(self, target: BallTrack) -> None:
        target.reached = True
        self.collected_points.append((target.x, target.y))
        reached_id = target.track_id

        self.target_id = None
        self.mode = self.MODE_BALL_WAIT
        self.ball_wait_until = time.monotonic() + self.ball_search_wait
        self.clear_active_path()
        self.clear_target()
        self.publish_ball_world()
        self.publish_stop()
        self.publish_status(
            f'Đã lấy B{reached_id}; chờ kiểm tra còn bóng gần đó.'
        )
        self.get_logger().info(
            f'Đã lấy B{reached_id} tại '
            f'({target.x:.2f}, {target.y:.2f}) m.'
        )

    def prepare_return_to_patrol(self) -> None:
        if not self.patrol_waypoints:
            self.mode = self.MODE_COMPLETE
            return

        start_index = max(
            0,
            self.saved_patrol_index - self.resume_search_back,
        )
        end_index = min(
            len(self.patrol_waypoints) - 1,
            self.saved_patrol_index + self.resume_search_ahead,
        )

        candidate_indices = range(start_index, end_index + 1)
        self.resume_patrol_index = min(
            candidate_indices,
            key=lambda index: math.hypot(
                self.patrol_waypoints[index][0] - self.robot_x,
                self.patrol_waypoints[index][1] - self.robot_y,
            ),
        )

        self.mode = self.MODE_RETURN
        self.clear_active_path()
        self.publish_resume_point()

        point = self.patrol_waypoints[self.resume_patrol_index]
        self.publish_status(
            'Hết bóng gần đó; quay lại điểm zigzag gần điểm đã lưu: '
            f'W{self.resume_patrol_index} '
            f'({point[0]:.2f}, {point[1]:.2f}) m.'
        )
        self.get_logger().info(
            f'Quay lại waypoint {self.resume_patrol_index} '
            f'từ waypoint đã lưu {self.saved_patrol_index}.'
        )

    def is_inside_world(self, x: float, y: float) -> bool:
        return (
            self.map_min_x <= x <= self.map_max_x
            and self.map_min_y <= y <= self.map_max_y
        )

    def world_to_cell(self, x: float, y: float) -> GridCell:
        ix = int(round((x - self.map_min_x) / self.grid_resolution))
        iy = int(round((y - self.map_min_y) / self.grid_resolution))
        return ix, iy

    def cell_to_world(self, cell: GridCell) -> WorldPoint:
        ix, iy = cell
        x = self.map_min_x + ix * self.grid_resolution
        y = self.map_min_y + iy * self.grid_resolution
        return x, y

    def valid_cell(self, cell: GridCell) -> bool:
        x, y = self.cell_to_world(cell)
        return self.is_inside_world(x, y) and cell not in self.occupied_cells

    def neighbors(self, cell: GridCell) -> List[Tuple[GridCell, float]]:
        result: List[Tuple[GridCell, float]] = []
        ix, iy = cell

        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue

                candidate = (ix + dx, iy + dy)
                if not self.valid_cell(candidate):
                    continue

                cost = math.sqrt(2.0) if dx != 0 and dy != 0 else 1.0
                result.append((candidate, cost))

        return result

    @staticmethod
    def heuristic(a: GridCell, b: GridCell) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def a_star(self, start: GridCell, goal: GridCell) -> List[GridCell]:
        if not self.valid_cell(start) or not self.valid_cell(goal):
            return []

        frontier: List[Tuple[float, GridCell]] = []
        heapq.heappush(frontier, (0.0, start))

        came_from: Dict[GridCell, Optional[GridCell]] = {start: None}
        cost_so_far: Dict[GridCell, float] = {start: 0.0}

        while frontier:
            _, current = heapq.heappop(frontier)
            if current == goal:
                break

            for next_cell, step_cost in self.neighbors(current):
                new_cost = cost_so_far[current] + step_cost
                if (
                    next_cell not in cost_so_far
                    or new_cost < cost_so_far[next_cell]
                ):
                    cost_so_far[next_cell] = new_cost
                    priority = new_cost + self.heuristic(next_cell, goal)
                    heapq.heappush(frontier, (priority, next_cell))
                    came_from[next_cell] = current

        if goal not in came_from:
            return []

        path: List[GridCell] = []
        current: Optional[GridCell] = goal
        while current is not None:
            path.append(current)
            current = came_from[current]

        path.reverse()
        return path

    def plan_path_to_point(self, goal: WorldPoint, label: str) -> bool:
        start_cell = self.world_to_cell(self.robot_x, self.robot_y)
        goal_cell = self.world_to_cell(goal[0], goal[1])
        cell_path = self.a_star(start_cell, goal_cell)

        if not cell_path:
            self.clear_active_path()
            self.publish_status(f'Không tìm được đường tới {label}.')
            return False

        self.path_points = [self.cell_to_world(cell) for cell in cell_path]
        self.path_index = 1 if len(self.path_points) > 1 else 0
        self.path_goal = goal
        self.last_plan_time = time.monotonic()
        self.publish_path()
        return True

    def clear_active_path(self) -> None:
        self.path_points = []
        self.path_index = 0
        self.path_goal = None
        self.last_plan_time = 0.0
        self.publish_path()

    def control_loop(self) -> None:
        now = time.monotonic()

        if now - self.last_patrol_publish_time >= 1.0:
            self.publish_patrol_path()
            self.last_patrol_publish_time = now

        if not self.have_odom:
            self.publish_stop()
            return

        if now - self.last_odom_time > self.odom_timeout:
            self.publish_stop()
            self.publish_status('Mất odometry, xe đã dừng an toàn.')
            return

        if self.mode == self.MODE_COMPLETE:
            self.publish_stop()
            return

        if self.mode == self.MODE_BALL_WAIT:
            self.publish_stop()
            if now < self.ball_wait_until:
                return

            if self.try_start_ball_intercept():
                return

            self.prepare_return_to_patrol()
            return

        if self.mode in (self.MODE_PATROL, self.MODE_RETURN):
            if self.try_start_ball_intercept():
                return

        if self.mode == self.MODE_PATROL:
            self.control_patrol(now)
            return

        if self.mode == self.MODE_TO_BALL:
            self.control_to_ball(now)
            return

        if self.mode == self.MODE_RETURN:
            self.control_return_to_patrol(now)
            return

        self.publish_stop()

    def control_patrol(self, now: float) -> None:
        if self.patrol_index >= len(self.patrol_waypoints):
            if self.patrol_loop:
                self.patrol_index = 1 if len(self.patrol_waypoints) > 1 else 0
                self.clear_active_path()
            else:
                self.mode = self.MODE_COMPLETE
                self.clear_active_path()
                self.publish_stop()
                self.publish_status('Đã hoàn thành toàn bộ quỹ đạo zigzag.')
                return

        goal = self.patrol_waypoints[self.patrol_index]
        distance = math.hypot(goal[0] - self.robot_x, goal[1] - self.robot_y)

        if distance <= self.waypoint_tolerance:
            self.patrol_index += 1
            self.clear_active_path()
            return

        self.navigate_to_goal(
            goal,
            now,
            f'waypoint zigzag W{self.patrol_index}',
        )
        self.publish_status(
            f'PATROL zigzag | W{self.patrol_index}/'
            f'{len(self.patrol_waypoints) - 1} | còn {distance:.2f} m'
        )

    def control_to_ball(self, now: float) -> None:
        if self.target_id is None:
            self.mode = self.MODE_BALL_WAIT
            self.ball_wait_until = now + self.ball_search_wait
            return

        target = self.tracks.get(self.target_id)
        if target is None or target.reached:
            self.target_id = None
            self.mode = self.MODE_BALL_WAIT
            self.ball_wait_until = now + self.ball_search_wait
            return

        goal = (target.x, target.y)
        distance = math.hypot(goal[0] - self.robot_x, goal[1] - self.robot_y)

        if distance <= self.goal_tolerance:
            self.finish_ball_pickup(target)
            return

        self.navigate_to_goal(goal, now, f'bóng B{target.track_id}')
        self.publish_target(target)
        self.publish_status(
            f'TO_BALL B{target.track_id} | còn {distance:.2f} m | '
            f'sẽ quay về vùng W{self.saved_patrol_index}'
        )

    def control_return_to_patrol(self, now: float) -> None:
        if not self.patrol_waypoints:
            self.mode = self.MODE_COMPLETE
            self.publish_stop()
            return

        goal = self.patrol_waypoints[self.resume_patrol_index]
        distance = math.hypot(goal[0] - self.robot_x, goal[1] - self.robot_y)

        if distance <= self.waypoint_tolerance:
            self.patrol_index = min(
                self.resume_patrol_index + 1,
                len(self.patrol_waypoints),
            )
            self.mode = self.MODE_PATROL
            self.clear_active_path()
            self.clear_resume_point()
            self.publish_status(
                f'Đã trở lại W{self.resume_patrol_index}; tiếp tục zigzag.'
            )
            return

        self.navigate_to_goal(goal, now, 'điểm quay lại quỹ đạo')
        self.publish_resume_point()
        self.publish_status(
            f'RETURN_TO_ROUTE W{self.resume_patrol_index} | '
            f'còn {distance:.2f} m'
        )

    def navigate_to_goal(
        self,
        goal: WorldPoint,
        now: float,
        label: str,
    ) -> None:
        goal_changed = (
            self.path_goal is None
            or math.hypot(
                self.path_goal[0] - goal[0],
                self.path_goal[1] - goal[1],
            ) > self.grid_resolution
        )
        need_replan = (
            not self.path_points
            or goal_changed
            or now - self.last_plan_time >= self.replan_period
        )

        if need_replan and not self.plan_path_to_point(goal, label):
            self.publish_stop()
            return

        while self.path_index < len(self.path_points):
            waypoint = self.path_points[self.path_index]
            waypoint_distance = math.hypot(
                waypoint[0] - self.robot_x,
                waypoint[1] - self.robot_y,
            )
            if waypoint_distance > self.waypoint_tolerance:
                break
            self.path_index += 1

        if self.path_index >= len(self.path_points):
            waypoint = goal
        else:
            waypoint = self.path_points[self.path_index]

        self.drive_to_waypoint(waypoint)

    def drive_to_waypoint(self, waypoint: WorldPoint) -> None:
        dx = waypoint[0] - self.robot_x
        dy = waypoint[1] - self.robot_y
        distance = math.hypot(dx, dy)

        desired_yaw = math.atan2(dy, dx)
        heading_error = self.normalize_angle(desired_yaw - self.robot_yaw)

        command = Twist()
        command.angular.z = self.clamp(
            self.angular_gain * heading_error,
            -self.max_angular_speed,
            self.max_angular_speed,
        )

        if abs(heading_error) < self.rotate_only_angle:
            speed_scale = max(
                0.15,
                1.0 - abs(heading_error) / self.rotate_only_angle,
            )
            command.linear.x = min(
                self.max_linear_speed,
                self.linear_gain * distance,
            ) * speed_scale
        else:
            command.linear.x = 0.0

        self.cmd_pub.publish(command)

    @staticmethod
    def clamp(value: float, minimum: float, maximum: float) -> float:
        return max(minimum, min(value, maximum))

    def publish_robot_world_pose(self, stamp) -> None:
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'tennis_world'
        msg.pose.position.x = self.robot_x
        msg.pose.position.y = self.robot_y
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = math.sin(self.robot_yaw / 2.0)
        msg.pose.orientation.w = math.cos(self.robot_yaw / 2.0)
        self.robot_world_pub.publish(msg)

    def publish_stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def publish_ball_world(self) -> None:
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'

        for track_id in sorted(self.tracks):
            track = self.tracks[track_id]
            if track.reached:
                continue

            pose = Pose()
            pose.position.x = track.x
            pose.position.y = track.y
            pose.position.z = 0.0335
            pose.orientation.w = 1.0
            msg.poses.append(pose)

        self.ball_world_pub.publish(msg)

    def publish_target(self, target: BallTrack) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'
        msg.pose.position.x = target.x
        msg.pose.position.y = target.y
        msg.pose.position.z = 0.0335
        msg.pose.orientation.w = 1.0
        self.target_pub.publish(msg)

    def clear_target(self) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'
        msg.pose.position.x = float('nan')
        msg.pose.position.y = float('nan')
        msg.pose.orientation.w = 1.0
        self.target_pub.publish(msg)

    def publish_resume_point(self) -> None:
        if not self.patrol_waypoints:
            return

        point = self.patrol_waypoints[self.resume_patrol_index]
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'
        msg.pose.position.x = point[0]
        msg.pose.position.y = point[1]
        msg.pose.orientation.w = 1.0
        self.resume_pub.publish(msg)

    def clear_resume_point(self) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'
        msg.pose.position.x = float('nan')
        msg.pose.position.y = float('nan')
        msg.pose.orientation.w = 1.0
        self.resume_pub.publish(msg)

    def publish_path(self) -> None:
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'

        for x, y in self.path_points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)

        self.path_pub.publish(msg)

    def publish_patrol_path(self) -> None:
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tennis_world'

        for x, y in self.patrol_waypoints:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)

        self.patrol_path_pub.publish(msg)

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def destroy_node(self) -> bool:
        for _ in range(3):
            self.publish_stop()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GridNavigationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('GridNavigation dừng bằng Ctrl+C.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

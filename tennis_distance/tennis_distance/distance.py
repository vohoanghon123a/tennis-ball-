"""Tennis-ball ranging using a calibrated ground plane and apparent size."""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def calculate_ball_geometry(
    cx, cy, x1, y1, x2, y2, focal_px,
    ball_diameter_mm=67.0,
    image_width_px=320.0,
    image_height_px=320.0,
    principal_point_x_px=None,
):
    """Return bbox and camera-frame geometry, or None for an invalid bbox."""
    width_px = x2 - x1
    height_px = y2 - y1
    if width_px <= 0.0 or height_px <= 0.0:
        return None

    diameter_px = (width_px + height_px) / 2.0
    if diameter_px < 3.0:
        return None

    ratio = width_px / height_px
    if ratio < 0.5 or ratio > 1.8:
        return None

    # Pinhole camera model: Z = fx * D / diameter_px.
    z_mm = focal_px * ball_diameter_mm / diameter_px
    cx0 = (
        image_width_px / 2.0
        if principal_point_x_px is None
        else principal_point_x_px
    )
    cy0 = image_height_px / 2.0
    x_mm = (cx - cx0) * z_mm / focal_px
    y_mm = (cy - cy0) * z_mm / focal_px
    r_mm = math.sqrt(x_mm ** 2 + y_mm ** 2 + z_mm ** 2)
    return width_px, height_px, diameter_px, x_mm, y_mm, z_mm, r_mm


def calculate_ground_plane_geometry(
    cx, cy, focal_x_px, focal_y_px,
    camera_height_mm, ball_center_height_mm,
    principal_point_x_px, principal_point_y_px,
    camera_pitch_rad=0.0,
):
    """
    Back-project a detected ball centre onto its known horizontal plane.

    Camera coordinates are X right, Y down and Z forward.  Positive pitch
    means that the optical axis points down.  The returned values are
    ``(x_mm, z_mm, range_mm)`` or ``None`` when the ray does not meet the
    plane in front of the camera.
    """
    if focal_x_px <= 0.0 or focal_y_px <= 0.0:
        return None
    plane_drop = camera_height_mm - ball_center_height_mm
    if plane_drop <= 0.0:
        return None

    x_ray = (cx - principal_point_x_px) / focal_x_px
    y_ray = (cy - principal_point_y_px) / focal_y_px
    cos_pitch = math.cos(camera_pitch_rad)
    sin_pitch = math.sin(camera_pitch_rad)

    # Rotate the ray around camera X into a level robot frame.
    down_ray = cos_pitch * y_ray + sin_pitch
    forward_ray = cos_pitch - sin_pitch * y_ray
    if down_ray <= 1e-6 or forward_ray <= 1e-6:
        return None

    scale = plane_drop / down_ray
    x_mm = scale * x_ray
    z_mm = scale * forward_ray
    range_mm = math.hypot(x_mm, z_mm)
    return x_mm, z_mm, range_mm


def fuse_ground_and_size(ground, size, ground_weight, size_weight):
    """Fuse two camera-plane measurements with explicit confidence weights."""
    if ground is None:
        return size
    if size is None:
        return ground
    ground_weight = max(0.0, ground_weight)
    size_weight = max(0.0, size_weight)
    total = ground_weight + size_weight
    if total <= 1e-9:
        return ground
    x_mm = (ground_weight * ground[0] + size_weight * size[0]) / total
    z_mm = (ground_weight * ground[1] + size_weight * size[1]) / total
    return x_mm, z_mm, math.hypot(x_mm, z_mm)


class DistanceNode(Node):
    """Convert YOLO bounding boxes into one canonical distance result."""

    def __init__(self):
        super().__init__('distance_node')
        self.create_subscription(String, '/tennis/pixels', self.pixel_callback, 10)
        self.distance_pub = self.create_publisher(
            String, '/tennis/ball_distance', 10
        )

        self.declare_parameter('ball_diameter_mm', 67.0)
        # Auto-calibration Gazebo: 800 distance samples, aspect ratio preserved.
        # Equivalent calibrated focal: fx = 176.305970 px.
        self.declare_parameter('known_distance_mm', 1000.0)
        self.declare_parameter('known_pixel_diameter', 11.812500)
        self.declare_parameter('image_width_px', 320.0)
        self.declare_parameter('image_height_px', 320.0)
        self.declare_parameter('principal_point_x_px', 159.571429)
        self.declare_parameter('principal_point_y_px', 160.0)
        self.declare_parameter('focal_y_px', 176.305970)
        self.declare_parameter('camera_height_mm', 180.0)
        # Gazebo ball poses use a centre height of 40 mm.
        self.declare_parameter('ball_center_height_mm', 40.0)
        self.declare_parameter('camera_pitch_rad', 0.0)
        self.declare_parameter('use_ground_plane', True)
        self.declare_parameter('ground_weight', 0.80)
        self.declare_parameter('size_weight', 0.20)
        self.declare_parameter('max_sensor_disagreement_mm', 350.0)
        self.declare_parameter('max_distance_mm', 18000.0)
        self.declare_parameter('debug_geometry', False)

        self.ball_diameter_mm = self._float_parameter('ball_diameter_mm')
        self.known_distance_mm = self._float_parameter('known_distance_mm')
        self.known_pixel_diameter = self._float_parameter(
            'known_pixel_diameter'
        )
        self.image_width_px = self._float_parameter('image_width_px')
        self.image_height_px = self._float_parameter('image_height_px')
        self.principal_point_x_px = self._float_parameter(
            'principal_point_x_px'
        )
        self.principal_point_y_px = self._float_parameter(
            'principal_point_y_px'
        )
        self.focal_y_px = self._float_parameter('focal_y_px')
        self.camera_height_mm = self._float_parameter('camera_height_mm')
        self.ball_center_height_mm = self._float_parameter(
            'ball_center_height_mm'
        )
        self.camera_pitch_rad = self._float_parameter('camera_pitch_rad')
        self.use_ground_plane = bool(
            self.get_parameter('use_ground_plane').value
        )
        self.ground_weight = self._float_parameter('ground_weight')
        self.size_weight = self._float_parameter('size_weight')
        self.max_sensor_disagreement_mm = self._float_parameter(
            'max_sensor_disagreement_mm'
        )
        self.max_distance_mm = self._float_parameter('max_distance_mm')
        self.debug_geometry = bool(
            self.get_parameter('debug_geometry').value
        )

        if min(
            self.ball_diameter_mm,
            self.known_distance_mm,
            self.known_pixel_diameter,
            self.image_width_px,
            self.image_height_px,
        ) <= 0.0:
            raise ValueError('Thông số camera và calibration phải lớn hơn 0')

        # Calibration supplied by the existing project:
        # fx = known_pixel_diameter * known_distance / real_diameter.
        self.focal_px = (
            self.known_pixel_diameter
            * self.known_distance_mm
            / self.ball_diameter_mm
        )
        self.get_logger().info(
            'Distance node ready | '
            f'D={self.ball_diameter_mm:.1f} mm | '
            f'calibration={self.known_pixel_diameter:.1f} px at '
            f'{self.known_distance_mm:.1f} mm | fx={self.focal_px:.2f} px'
        )

    def _float_parameter(self, name):
        return float(self.get_parameter(name).value)

    def pixel_callback(self, msg):
        try:
            if '|' not in msg.data:
                self.get_logger().warning(
                    f'Sai format /tennis/pixels: {msg.data}'
                )
                return

            frame_part, boxes_part = msg.data.split('|', 1)
            frame_id = int(frame_part)
            output_balls = []

            for item in boxes_part.split(';'):
                fields = item.split(',')
                # New detector messages may append circle centre, diameter and
                # fit quality.  Seven-field messages remain supported.
                if len(fields) not in (7, 11):
                    continue
                try:
                    cx, cy, confidence, x1, y1, x2, y2 = map(float, fields[:7])
                except ValueError:
                    continue

                circle_quality = 0.0
                if len(fields) == 11:
                    try:
                        circle_cx, circle_cy, circle_diameter, circle_quality = (
                            map(float, fields[7:11])
                        )
                    except ValueError:
                        circle_quality = 0.0
                    if circle_quality >= 0.35 and circle_diameter >= 3.0:
                        cx, cy = circle_cx, circle_cy
                        radius = circle_diameter / 2.0
                        x1, y1 = cx - radius, cy - radius
                        x2, y2 = cx + radius, cy + radius

                geometry = calculate_ball_geometry(
                    cx, cy, x1, y1, x2, y2,
                    self.focal_px,
                    self.ball_diameter_mm,
                    self.image_width_px,
                    self.image_height_px,
                    self.principal_point_x_px,
                )
                if geometry is None:
                    continue
                (
                    width_px, height_px, diameter_px,
                    x_mm, y_mm, z_mm, r_mm,
                ) = geometry
                size_measurement = (x_mm, z_mm, math.hypot(x_mm, z_mm))
                ground_measurement = None
                if self.use_ground_plane:
                    ground_measurement = calculate_ground_plane_geometry(
                        cx, cy, self.focal_px, self.focal_y_px,
                        self.camera_height_mm, self.ball_center_height_mm,
                        self.principal_point_x_px,
                        self.principal_point_y_px,
                        self.camera_pitch_rad,
                    )

                # A partial-circle fit is more trustworthy than a raw box.
                size_weight = self.size_weight * max(0.25, circle_quality)
                if ground_measurement is not None:
                    disagreement = abs(ground_measurement[1] - z_mm)
                    if disagreement > self.max_sensor_disagreement_mm:
                        # Occlusion commonly truncates the apparent diameter;
                        # retain the plane estimate and reject the bad size cue.
                        size_weight = 0.0
                fused = fuse_ground_and_size(
                    ground_measurement,
                    size_measurement,
                    self.ground_weight,
                    size_weight,
                )
                if fused is None:
                    continue
                x_mm, z_mm, _ = fused
                y_mm = self.ball_center_height_mm - self.camera_height_mm
                r_mm = math.sqrt(x_mm ** 2 + y_mm ** 2 + z_mm ** 2)
                if r_mm > self.max_distance_mm:
                    continue

                output_balls.append(
                    f'{cx:.1f},{cy:.1f},{confidence:.3f},'
                    f'{x1:.1f},{y1:.1f},{x2:.1f},{y2:.1f},'
                    f'{diameter_px:.2f},{x_mm:.2f},{y_mm:.2f},'
                    f'{z_mm:.2f},{r_mm:.2f}'
                )
                if self.debug_geometry:
                    self.get_logger().info(
                        f'width={width_px:.1f} px | '
                        f'height={height_px:.1f} px | '
                        f'diameter={diameter_px:.1f} px | '
                        f'fx={self.focal_px:.1f} px | '
                        f'Z={z_mm:.0f} mm | X={x_mm:.0f} mm | '
                        f'R={r_mm:.0f} mm'
                    )

            output = String()
            output.data = f'{frame_id}|' + ';'.join(output_balls)
            self.distance_pub.publish(output)
        except (TypeError, ValueError) as error:
            self.get_logger().error(f'Distance node error: {error}')


def main(args=None):
    rclpy.init(args=args)
    node = DistanceNode()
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

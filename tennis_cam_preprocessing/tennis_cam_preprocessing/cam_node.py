import time

import cv2
import rclpy  # for ROS 2

# delacre library
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class CamNode(Node): ## initial a node from ROS2
    """
    Nhận ảnh từ camera ảo Gazebo:

        /tennis/gazebo_image

    Sau đó:
        - chuyển ROS Image sang OpenCV
        - resize ảnh
        - tự tạo frame_id dạng số
        - publish sang /tennis/raw_image
        - publish thời gian xử lý sang /tennis/cam_timing
    """

    def __init__(self):
        super().__init__('cam_node')

        self.bridge = CvBridge()

        # =====================================================
        # ROS PARAMETERS
        # =====================================================

        self.declare_parameter(
            'input_topic',
            '/tennis/gazebo_image'
        )

        self.declare_parameter(
            'output_topic',
            '/tennis/raw_image'
        )

        self.declare_parameter(
            'output_size',
            320
        )

        self.declare_parameter(
            'keep_aspect_ratio',
            False
        )

        self.input_topic = (
            self.get_parameter('input_topic')
            .get_parameter_value()
            .string_value
        )

        self.output_topic = (
            self.get_parameter('output_topic')
            .get_parameter_value()
            .string_value
        )

        self.output_size = (
            self.get_parameter('output_size')
            .get_parameter_value()
            .integer_value
        )

        self.keep_aspect_ratio = (
            self.get_parameter('keep_aspect_ratio')
            .get_parameter_value()
            .bool_value
        )

        if self.output_size <= 0:
            raise ValueError(
                'output_size phải lớn hơn 0.'
            )

        if self.input_topic == self.output_topic:
            raise ValueError(
                'input_topic và output_topic không được giống nhau.'
            )

        # =====================================================
        # PUBLISHERS
        # =====================================================

        self.image_pub = self.create_publisher(
            Image,
            self.output_topic,
            qos_profile_sensor_data
        )

        self.timing_pub = self.create_publisher(
            String,
            '/tennis/cam_timing',
            10
        )

        # =====================================================
        # SUBSCRIBER
        # =====================================================

        self.image_sub = self.create_subscription(
            Image,
            self.input_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        # =====================================================
        # BIẾN TRẠNG THÁI
        # =====================================================

        self.frame_id = 0
        self.failed_frame_count = 0

        self.get_logger().info(
            'Node 1: CamNode sử dụng camera ảo Gazebo.'
        )

        self.get_logger().info(
            f'Node 1: Nhận ảnh từ: {self.input_topic}'
        )

        self.get_logger().info(
            f'Node 1: Publish ảnh đến: {self.output_topic}'
        )

        self.get_logger().info(
            f'Node 1: Kích thước đầu ra: '
            f'{self.output_size}x{self.output_size}'
        )

        self.get_logger().info(
            f'Node 1: Giữ tỷ lệ ảnh: '
            f'{self.keep_aspect_ratio}'
        )

    def resize_with_padding(self, frame):
        """
        Resize ảnh nhưng giữ nguyên tỷ lệ.

        Ví dụ:
            640x480
                ↓
            320x240
                ↓
            thêm viền đen để thành 320x320
        """

        original_height, original_width = frame.shape[:2]

        scale = min(
            self.output_size / original_width,
            self.output_size / original_height
        )

        new_width = max(
            1,
            int(round(original_width * scale))
        )

        new_height = max(
            1,
            int(round(original_height * scale))
        )

        resized = cv2.resize(
            frame,
            (new_width, new_height),
            interpolation=cv2.INTER_LINEAR
        )

        vertical_padding = (
            self.output_size - new_height
        )

        horizontal_padding = (
            self.output_size - new_width
        )

        top = vertical_padding // 2
        bottom = vertical_padding - top

        left = horizontal_padding // 2
        right = horizontal_padding - left

        output_frame = cv2.copyMakeBorder(
            resized,
            top=top,
            bottom=bottom,
            left=left,
            right=right,
            borderType=cv2.BORDER_CONSTANT,
            value=(0, 0, 0)
        )

        return output_frame

    def image_callback(self, msg):
        """
        Hàm được gọi mỗi khi nhận một frame mới từ Gazebo.
        """

        callback_start = time.perf_counter()

        # =====================================================
        # CHUYỂN ROS IMAGE → OPENCV
        # =====================================================

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

        except Exception as error:
            self.failed_frame_count += 1

            if self.failed_frame_count % 30 == 1:
                self.get_logger().error(
                    'Node 1: Không chuyển được ROS Image '
                    f'sang OpenCV: {error}'
                )

            return

        if frame is None or frame.size == 0:
            self.failed_frame_count += 1

            if self.failed_frame_count % 30 == 1:
                self.get_logger().warning(
                    'Node 1: Frame nhận từ Gazebo bị rỗng.'
                )

            return

        self.failed_frame_count = 0

        # =====================================================
        # TẠO FRAME ID DẠNG SỐ
        # =====================================================

        self.frame_id += 1
        current_frame_id = self.frame_id

        # =====================================================
        # RESIZE ẢNH
        # =====================================================

        if self.keep_aspect_ratio:
            processed_frame = self.resize_with_padding(
                frame
            )

        else:
            processed_frame = cv2.resize(
                frame,
                (
                    self.output_size,
                    self.output_size
                ),
                interpolation=cv2.INTER_LINEAR
            )

        # =====================================================
        # CHUYỂN OPENCV → ROS IMAGE
        # =====================================================

        try:
            output_msg = self.bridge.cv2_to_imgmsg(
                processed_frame,
                encoding='bgr8'
            )

        except Exception as error:
            self.get_logger().error(
                'Node 1: Không chuyển được OpenCV sang '
                f'ROS Image: {error}'
            )

            return

        # Giữ timestamp của ảnh Gazebo.
        output_msg.header.stamp = msg.header.stamp

        # Không giữ frame_id của Gazebo vì nó là chuỗi:
        # test_camera/camera_link/rgb_camera
        #
        # Thay bằng số:
        # 1, 2, 3, 4, ...
        output_msg.header.frame_id = str(
            current_frame_id
        )

        # Publish ảnh cho AiNode và UiNode.
        self.image_pub.publish(
            output_msg
        )

        # =====================================================
        # TÍNH THỜI GIAN XỬ LÝ
        # =====================================================

        processing_time_ms = (
            time.perf_counter() - callback_start
        ) * 1000.0

        # =====================================================
        # PUBLISH THỜI GIAN
        # =====================================================

        timing_msg = String()

        timing_msg.data = (
            f'{current_frame_id},'
            f'{processing_time_ms:.4f}'
        )

        self.timing_pub.publish(
            timing_msg
        )

        # Chỉ log mỗi 30 frame.
        if current_frame_id % 30 == 0:
            input_height, input_width = frame.shape[:2]

            output_height, output_width = (
                processed_frame.shape[:2]
            )

            self.get_logger().info(
                f'Node 1 | Frame {current_frame_id} | '
                f'Input: {input_width}x{input_height} | '
                f'Output: {output_width}x{output_height} | '
                f'Process: {processing_time_ms:.4f} ms'
            )


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = CamNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().info(
                'Node 1: Dừng bằng Ctrl+C.'
            )

    except Exception as error:
        print(
            f'Lỗi khi chạy CamNode Gazebo: {error}'
        )

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

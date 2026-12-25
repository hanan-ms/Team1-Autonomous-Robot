import cv2
import os
from pathlib import Path
import rclpy
import numpy as np
from autonomous_interfaces.msg import LaneState

from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')

        self.bridge = CvBridge()
        self.printed_size = False

        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )

        self.debug_pub = self.create_publisher(
            Image,
            '/perception/lane_debug',
            1
        )
        self.mask_pub = self.create_publisher(
            Image,
            '/perception/lane_mask',
            1
        )

        self.get_logger().info('Waiting for camera images...')
        self.lanes_pub = self.create_publisher(
            LaneState,
            '/perception/lanes',
            1
        )
    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )
        except CvBridgeError as error:
            self.get_logger().error(str(error))
            return

        height, width = frame.shape[:2]

        y_start = int(0.70 * height)
        y_end = int(0.95 * height)
	        # Crop the selected road region.
        roi = frame[y_start:y_end, :]

        # Convert the image from BGR to HSV.
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        # Select dark pixels with low colour saturation.
        mask = cv2.inRange(
            hsv,
            (0, 0, 0),
            (179, 80, 80)
        )

        debug = frame.copy()

        cv2.rectangle(
            debug,
            (0, y_start),
            (width - 1, y_end),
            (0, 255, 0),
            2
        )
	        # Measure at the middle of the cropped mask.
        scan_y = int(0.50 * mask.shape[0])

        # Use a narrow band of five rows.
        band = mask[max(0, scan_y - 2):scan_y + 3, :]

        # Find columns containing white pixels.
        white_x = np.flatnonzero(np.any(band > 0, axis=0))

        boundaries = []

        if white_x.size > 0:
            # Split the white columns into separate groups.
            split_at = np.where(np.diff(white_x) > 2)[0] + 1
            groups = np.split(white_x, split_at)

            for group in groups:
                group_width = group[-1] - group[0] + 1

                # Initial size limits for this simulation.
                if 2 <= group_width <= 40:
                    boundaries.append(float(group.mean()))

        # Convert the scan row back to full-image coordinates.
        image_y = y_start + scan_y

        cv2.line(
            debug,
            (0, image_y),
            (width - 1, image_y),
            (255, 100, 0),
            1
        )

        # Mark detected boundaries in red.
        for x in boundaries:
            cv2.circle(
                debug,
                (int(round(x)), image_y),
                4,
                (0, 0, 255),
                -1
            )

        text = f'INVALID: found {len(boundaries)} boundaries'
        text_color = (0, 0, 255)

        if len(boundaries) == 3:
            left_edge, middle_edge, right_edge = boundaries

            left_center = (left_edge + middle_edge) / 2.0
            right_center = (middle_edge + right_edge) / 2.0

            image_center = (width - 1) / 2.0
            right_error = right_center - image_center

            # Left-lane centre: cyan.
            cv2.circle(
                debug,
                (int(round(left_center)), image_y),
                6,
                (255, 255, 0),
                -1
            )

            # Right-lane centre: yellow.
            cv2.circle(
                debug,
                (int(round(right_center)), image_y),
                6,
                (0, 255, 255),
                -1
            )

            text = (
                f'L={left_center:.1f} R={right_center:.1f} '
                f'R_error={right_error:.1f}px'
            )
            text_color = (0, 255, 255)

        cv2.putText(
            debug,
            text,
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            text_color,
            1
        )
        lane_state = LaneState()

        # Keep the timestamp and camera frame of the source image.
        lane_state.header = msg.header
        lane_state.image_width = width
        lane_state.valid = len(boundaries) == 3

        if lane_state.valid:
            lane_state.left_center_px = float(left_center)
            lane_state.right_center_px = float(right_center)

            lane_state.left_error_px = float(
                left_center - image_center
            )
            lane_state.right_error_px = float(right_error)

        else:
            # Missing detection is not a zero steering error.
            lane_state.left_center_px = float('nan')
            lane_state.right_center_px = float('nan')
            lane_state.left_error_px = float('nan')
            lane_state.right_error_px = float('nan')

        # Control data takes priority over optional inspection images.
        # Preserve the camera timestamp: processing must not make old data look fresh.
        self.lanes_pub.publish(lane_state)

        if self.mask_pub.get_subscription_count() > 0:
            mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
            mask_msg.header = msg.header
            self.mask_pub.publish(mask_msg)

        if self.debug_pub.get_subscription_count() > 0:
            debug_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)

        if not self.printed_size:
            self.get_logger().info(
                f'Image: {width}x{height}, '
                f'ROI rows: {y_start} to {y_end}'
            )
            self.printed_size = True


def main(args=None):
    # 640x480 RGB frames exceed the default Fast DDS 512 KiB SHM segment.
    # Respect an explicit external profile; otherwise use this package's profile.
    os.environ.setdefault(
        'FASTRTPS_DEFAULT_PROFILES_FILE',
        str(Path(__file__).resolve().with_name('fastdds_large_data.xml')),
    )
    rclpy.init(args=args)
    node = LaneDetector()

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

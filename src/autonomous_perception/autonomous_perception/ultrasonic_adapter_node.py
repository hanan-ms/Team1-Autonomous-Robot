import math
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class UltrasonicAdapter(Node):
    def __init__(self):
        super().__init__('ultrasonic_adapter')

        self.range_pub = self.create_publisher(
            Range,
            '/ultrasonic/range',
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/ultrasonic/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('Waiting for ultrasonic scans...')

    def scan_callback(self, msg):
        reading = Range()

        reading.header = msg.header
        reading.radiation_type = Range.ULTRASOUND
        reading.field_of_view = float(
            msg.angle_max - msg.angle_min
        )
        reading.min_range = msg.range_min
        reading.max_range = msg.range_max

        rays = list(msg.ranges)

        too_close = any(
            r == -math.inf
            or (
                math.isfinite(r)
                and 0.0 <= r < msg.range_min
            )
            for r in rays
        )

        valid = [
            float(r)
            for r in rays
            if math.isfinite(r)
            and msg.range_min <= r <= msg.range_max
        ]

        if too_close:
            reading.range = -math.inf

        elif valid:
            reading.range = min(valid)

        elif rays and all(r == math.inf for r in rays):
            reading.range = math.inf

        else:
            reading.range = math.nan

        self.range_pub.publish(reading)


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicAdapter()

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

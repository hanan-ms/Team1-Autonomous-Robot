import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

from autonomous_interfaces.msg import ObstacleState


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')

        self.declare_parameter('detect_distance_m', 0.8)
        self.declare_parameter('clear_distance_m', 1.0)

        self.detect_distance = float(
            self.get_parameter('detect_distance_m').value
        )
        self.clear_distance = float(
            self.get_parameter('clear_distance_m').value
        )

        if not (
            0.0 < self.detect_distance < self.clear_distance
            and math.isfinite(self.clear_distance)
        ):
            raise ValueError(
                'Distances must satisfy: 0 < detect < clear'
            )

        self.detected = False

        self.obstacle_pub = self.create_publisher(
            ObstacleState,
            '/perception/obstacles',
            10,
        )

        self.range_sub = self.create_subscription(
            Range,
            '/ultrasonic/range',
            self.range_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info('Obstacle detector started')

    def range_callback(self, msg):
        distance = float(msg.range)

        state = ObstacleState()
        state.header = msg.header
        state.distance_m = distance

        if distance == -math.inf:
            # The obstacle is closer than the minimum range.
            state.valid = True
            self.detected = True

        elif distance == math.inf:
            # No return within the sensor range.
            state.valid = True
            self.detected = False

        elif (
            math.isfinite(distance)
            and msg.min_range <= distance <= msg.max_range
        ):
            state.valid = True

            if distance <= self.detect_distance:
                self.detected = True
            elif distance > self.clear_distance:
                self.detected = False
            # Between the thresholds, keep the previous state.

        else:
            # Invalid readings must not clear the previous detection.
            state.valid = False

        state.obstacle_detected = self.detected
        self.obstacle_pub.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetector()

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
import math

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time

from geometry_msgs.msg import Twist
from autonomous_interfaces.msg import LaneState, ObstacleState
from nav_msgs.msg import Odometry

class MotionController(Node):
    def __init__(self):
        super().__init__('motion_controller')

        self.obstacle_state = None
        self.lane_state = None
        self.odom_state = None
        self.odom_yaw = None

        self.has_moved = False
        self.stop_latched = False
        self.state = 'FOLLOW_RIGHT'
        self.change_start_distance = 1.5
        self.change_start_pose = None

        # Initial values for a slow simulation test.
        self.forward_speed = 0.05
        self.steering_gain = 0.8
        self.max_turn_rate = 0.25
        self.data_timeout = 0.5

        self.cmd_pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.obstacle_sub = self.create_subscription(
            ObstacleState,
            '/perception/obstacles',
            self.obstacle_callback,
            1,
        )

        self.lane_sub = self.create_subscription(
            LaneState,
            '/perception/lanes',
            self.lane_callback,
            1,
        )
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            1,
        )

        self.timer = self.create_timer(
            0.05, self.control_step
        )

        self.get_logger().info(
            'Waiting for fresh obstacle and lane data'
        )

    def obstacle_callback(self, msg):
        self.obstacle_state = msg

    def lane_callback(self, msg):
        self.lane_state = msg
    def odom_callback(self, msg):
        self.odom_state = msg

        q = msg.pose.pose.orientation

        # Convert the orientation quaternion to yaw.
        self.odom_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

        position = msg.pose.pose.position

        self.get_logger().info(
            f'Odom: x={position.x:.3f} m, '
            f'y={position.y:.3f} m, '
            f'yaw={math.degrees(self.odom_yaw):.2f} deg',
            throttle_duration_sec=2.0,
        )
    def is_fresh(self, msg, now):
        if msg is None or not msg.valid:
            return False

        if now.nanoseconds <= 0:
            return False

        stamp = Time.from_msg(msg.header.stamp)
        age = (now - stamp).nanoseconds / 1e9

        return 0.0 <= age <= self.data_timeout

    def latch_stop(self, reason):
        if not self.stop_latched:
            self.get_logger().warning(reason)

        self.stop_latched = True

    def control_step(self):
        command = Twist()
        now = self.get_clock().now()

        obstacle_ok = self.is_fresh(
            self.obstacle_state, now
        )
        lane_ok = self.is_fresh(
            self.lane_state, now
        )

        if lane_ok:
            lane_ok = (
                self.lane_state.image_width > 1
                and math.isfinite(
                    self.lane_state.right_error_px
                )
            )
        change_requested = (
            self.state == 'FOLLOW_RIGHT'
            and not self.stop_latched
            and obstacle_ok
            and lane_ok
            and not self.obstacle_state.obstacle_detected
            and math.isfinite(
                self.obstacle_state.distance_m
            )
            and self.obstacle_state.distance_m
            <= self.change_start_distance
        )

        if change_requested:
            if self.odom_state is None:
                self.latch_stop(
                    'Cannot prepare lane change: odometry missing'
                )

            else:
                stamp = Time.from_msg(
                    self.odom_state.header.stamp
                )
                odom_age = (now - stamp).nanoseconds / 1e9

                position = self.odom_state.pose.pose.position

                pose_values = (
                    position.x,
                    position.y,
                    self.odom_yaw,
                )

                pose_ok = (
                    0.0 <= odom_age <= self.data_timeout
                    and self.odom_yaw is not None
                    and all(
                        math.isfinite(value)
                        for value in pose_values
                    )
                )

                if not pose_ok:
                    self.latch_stop(
                        'Cannot prepare lane change: odometry invalid or stale'
                    )

                else:
                    self.change_start_pose = pose_values
                    self.state = 'READY_CHANGE_LEFT'

                    self.latch_stop(
                        'READY_CHANGE_LEFT: '
                        f'range={self.obstacle_state.distance_m:.3f} m, '
                        f'x={position.x:.3f} m, '
                        f'y={position.y:.3f} m, '
                        f'yaw={math.degrees(self.odom_yaw):.2f} deg'
                    )

        if obstacle_ok and self.obstacle_state.obstacle_detected:
            self.latch_stop('Obstacle detected: stopping')

        elif not obstacle_ok or not lane_ok:
            if self.has_moved:
                def describe(data):
                    if data is None:
                        return 'missing'

                    stamp = Time.from_msg(data.header.stamp)
                    age = (now - stamp).nanoseconds / 1e9

                    return (
                        f'valid={data.valid}, '
                        f'age={age:.3f}s'
                    )

                error = getattr(
                    self.lane_state, 'right_error_px', None
                )
                width = getattr(
                    self.lane_state, 'image_width', None
                )

                self.latch_stop(
                    'Data stop: '
                    f'obstacle[{describe(self.obstacle_state)}], '
                    f'lane[{describe(self.lane_state)}], '
                    f'error={error}, width={width}'
                )
        elif not self.stop_latched:
            error_px = self.lane_state.right_error_px
            half_width = self.lane_state.image_width / 2.0

            normalized_error = error_px / half_width

            turn_rate = (
                -self.steering_gain * normalized_error
            )

            command.linear.x = self.forward_speed
            command.angular.z = max(
                -self.max_turn_rate,
                min(self.max_turn_rate, turn_rate),
            )

            self.has_moved = True

        self.cmd_pub.publish(command)

    def stop(self):
        self.stop_latched = True
        self.timer.cancel()
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO,
    )

    node = MotionController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
            rclpy.spin_once(node, timeout_sec=0.1)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
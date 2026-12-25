import rclpy
import math
import os
import json
from pathlib import Path
import numpy as np
from threading import Lock
from autonomous_localization.belief_grid import BeliefGrid
from autonomous_localization.motion_integration import body_motion, interpolate
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from collections import deque
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from sensor_msgs.msg import Imu, Range
from autonomous_interfaces.msg import LaneState


class MarkovLocalizer(Node):
    grid_type = BeliefGrid
    lane_type = LaneState
    lane_topic = '/perception/lanes'
    default_initial_y = -0.17
    node_name = 'markov_localizer'
    use_range_correction = True

    def lane_values(self, msg):
        return msg.left_center_px, msg.right_center_px

    def __init__(self):
        super().__init__(self.node_name)
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', self.default_initial_y)
        self.declare_parameter('initial_yaw_deg', 0.0)

        self.grid = self.grid_type(
            initial_x=self.get_parameter('initial_x').value,
            initial_y=self.get_parameter('initial_y').value,
            initial_yaw_deg=self.get_parameter('initial_yaw_deg').value,
        )

        self.trace_stream = None
        self.trace_lock = Lock()
        trace_path = os.environ.get('AUTONOMOUS_LOCALIZATION_TRACE')
        if trace_path:
            path = Path(trace_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            self.trace_stream = path.open('w', buffering=1)
            self.trace('INIT', initial=[self.get_parameter('initial_x').value,
                self.get_parameter('initial_y').value, self.get_parameter('initial_yaw_deg').value])

        x, y, theta = self.grid.most_likely_pose()

        self.get_logger().info(
            'PRIOR_READY | '
            f'x={x:.3f} m, y={y:.3f} m, '
            f'yaw={math.degrees(theta):.1f} deg | '
            f'sum={self.grid.belief.sum():.6f}'
        )
        self.odom_msg = None
        self.imu_msg = None
        self.lane_msg = None
        self.range_msg = None

        self.gyro_bias = None
        self.gyro_samples = []
        self.last_gyro_stamp_ns = None
        self.gyro_calibration_count = 500
        self.gyro_angle = 0.0
        self.integration_stamp_ns = None
        self.integration_rate = None
        self.gyro_history = deque(maxlen=2000)
        self.motion_fault = None
        self.wheel_distance = 0.0
        self.wheel_history = deque(maxlen=2000)
        self.last_prediction_sample = None
        self.range_history = deque(maxlen=200)
        self.last_range_stamp_ns = -1
        self.last_range_motion = None
        self.lane_history = deque(maxlen=200)
        self.last_lane_stamp_ns = -1
        self.last_lane_motion = None
        # Receive high-rate motion independently of the expensive grid update.
        self.input_group = MutuallyExclusiveCallbackGroup()
        self.input_lock = Lock()
        self.prediction_histories = ((), ())
        self.filter_group = MutuallyExclusiveCallbackGroup()
        self.tf_group = MutuallyExclusiveCallbackGroup()
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.pending_map_pose = None
        self.output_base = None
        self.last_pose_output_ns = -1
        self.tf_pending_lock = Lock()
        self.map_odom_correction = None
        self.tf_pose_stamp_ns = None
        self.last_tf_stamp_ns = -1
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/localization/pose',
            10,
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.receive_input(self.odom_callback), 50,
            callback_group=self.input_group,
        )

        self.imu_sub = self.create_subscription(
            Imu, '/imu/data_raw',
            self.receive_input(self.imu_callback),
            QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT),
            callback_group=self.input_group,
        )

        self.lane_sub = self.create_subscription(
            self.lane_type, self.lane_topic,
            self.receive_input(self.lane_callback), 10, callback_group=self.input_group,
        )

        self.range_sub = self.create_subscription(
            Range, '/ultrasonic/range',
            self.receive_input(self.range_callback), 10, callback_group=self.input_group,
        )

        self.timer = self.create_timer(
            1.0, self.report_inputs, callback_group=self.filter_group,
        )
        self.tf_timer = self.create_timer(
            0.05, self.broadcast_map_odom, callback_group=self.tf_group,
        )

        self.get_logger().info(
            'Localization input check started'
        )

    def receive_input(self, callback):
        def receive(msg):
            with self.input_lock:
                callback(msg)
        return receive

    def odom_callback(self, msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        self.trace('ODOM', stamp_ns=self.stamp_ns(msg), position=[p.x,p.y,p.z],
                   quaternion=[q.x,q.y,q.z,q.w], speed=v.linear.x, rate=v.angular.z)
        previous = self.odom_msg
        self.odom_msg = msg

        if (previous is None or self.gyro_bias is None
                or self.motion_fault is not None):
            return

        old_stamp = previous.header.stamp
        new_stamp = msg.header.stamp

        dt = (
            (new_stamp.sec - old_stamp.sec)
            + (new_stamp.nanosec - old_stamp.nanosec) / 1e9
        )

        if dt == 0.0:
            return

        if dt < 0.0 or dt > 0.5:
            self.motion_fault = 'Wheel time jumped or updates were lost'
            self.get_logger().error(self.motion_fault)
            return

        old = previous.pose.pose.position
        new = msg.pose.pose.position
        q = previous.pose.pose.orientation

        values = (
            old.x, old.y, new.x, new.y,
            q.x, q.y, q.z, q.w,
        )
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w

        if (not all(math.isfinite(v) for v in values)
                or not 0.9 <= norm <= 1.1):
            self.motion_fault = 'Invalid wheel odometry'
            self.get_logger().error(self.motion_fault)
            return

        dx = new.x - old.x
        dy = new.y - old.y
        distance = math.hypot(dx, dy)

        heading = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z),
        )

        # الحركة للخلف تكون مسافتها سالبة.
        if dx*math.cos(heading) + dy*math.sin(heading) < 0.0:
            distance = -distance

        self.wheel_distance += distance

        stamp_ns = new_stamp.sec * 1_000_000_000 + new_stamp.nanosec
        self.wheel_history.append(
            (stamp_ns, self.wheel_distance)
        )
    def imu_callback(self, msg):
        self.trace('IMU', stamp_ns=self.stamp_ns(msg), rate=msg.angular_velocity.z,
                   acceleration=[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z])
        self.imu_msg = msg

        if self.gyro_bias is not None:
            self.integrate_gyro(msg)
            return

        if self.odom_msg is None:
            return
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

        if stamp_ns <= 0:
            return

        if self.last_gyro_stamp_ns is not None:
            if stamp_ns == self.last_gyro_stamp_ns:
                return

            if stamp_ns < self.last_gyro_stamp_ns:
                self.gyro_samples.clear()

        self.last_gyro_stamp_ns = stamp_ns

        odom_stamp = self.odom_msg.header.stamp
        odom_ns = (
            odom_stamp.sec * 1_000_000_000
            + odom_stamp.nanosec
        )

        twist = self.odom_msg.twist.twist
        speed = math.hypot(twist.linear.x, twist.linear.y)
        turn_rate = abs(twist.angular.z)
        rate = msg.angular_velocity.z

        if (
            abs(stamp_ns - odom_ns) > 200_000_000
            or not all(
                math.isfinite(v)
                for v in (speed, turn_rate, rate)
            )
            or speed > 0.005
            or turn_rate > 0.01
        ):
            self.gyro_samples.clear()
            return

        self.gyro_samples.append(rate)

        if len(self.gyro_samples) >= self.gyro_calibration_count:
            count = len(self.gyro_samples)
            self.gyro_bias = sum(self.gyro_samples) / count

            variance = sum(
                (value - self.gyro_bias) ** 2
                for value in self.gyro_samples
            ) / (count - 1)

            self.get_logger().info(
                f'GYRO_CALIBRATED | samples={count} | '
                f'bias={self.gyro_bias:.6f} rad/s | '
                f'std={math.sqrt(variance):.6f} rad/s'
            )
    def integrate_gyro(self, msg):
        if self.motion_fault is not None:
            return

        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        rate = msg.angular_velocity.z - self.gyro_bias

        if stamp_ns <= 0:
            return

        if not math.isfinite(rate):
            self.motion_fault = 'Invalid gyro rate'
            self.get_logger().error(self.motion_fault)
            return

        if self.integration_stamp_ns is not None:
            if stamp_ns == self.integration_stamp_ns:
                return

            dt = (
                stamp_ns - self.integration_stamp_ns
            ) / 1e9

            if dt <= 0.0 or dt > 0.5:
                self.motion_fault = (
                    'Gyro time jumped or samples were lost'
                )
                self.get_logger().error(self.motion_fault)
                return

            self.gyro_angle += (
                0.5 * (self.integration_rate + rate) * dt
            )

        else:
            self.get_logger().info(
                'GYRO_INTEGRATION_READY'
            )

        self.integration_stamp_ns = stamp_ns
        self.integration_rate = rate

        self.gyro_history.append(
            (stamp_ns, self.gyro_angle)
        )
    def lane_callback(self, msg):
        self.trace('LANE_INPUT', stamp_ns=self.stamp_ns(msg), valid=msg.valid,
                   left=self.lane_values(msg)[0], right=self.lane_values(msg)[1])
        self.lane_msg = msg
        self.lane_history.append(msg)

    def range_callback(self, msg):
        self.trace('RANGE_INPUT', stamp_ns=self.stamp_ns(msg), measured=msg.range)
        self.range_msg = msg
        self.range_history.append(msg)

    @staticmethod
    def stamp_ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def trace(self, kind, **data):
        if self.trace_stream is not None:
            with self.trace_lock:
                self.trace_stream.write(json.dumps(dict(kind=kind, **data))+'\n')

    def trace_filter(self, kind, stamp_ns, **data):
        if self.trace_stream is None:
            return
        # Marginal means avoid computing a full covariance in the callback.
        p = self.grid.belief
        angular = p.sum(axis=(0,1))
        mean = [float(p.sum(axis=(1,2)) @ self.grid.x_values),
                float(p.sum(axis=(0,2)) @ self.grid.y_values),
                float(np.arctan2(angular @ np.sin(self.grid.theta_values),
                                  angular @ np.cos(self.grid.theta_values)))]
        self.trace(kind, stamp_ns=stamp_ns, mean=mean, **data)

    def destroy_node(self):
        if self.trace_stream is not None:
            self.trace_stream.close()
            self.trace_stream = None
        return super().destroy_node()

    def motion_at(self, stamp_ns):
        values = tuple(interpolate(h, stamp_ns) for h in self.prediction_histories)
        return values if all(v is not None for v in values) else None


    def predict_to(self, stamp_ns):
        motion = self.motion_at(stamp_ns)
        if motion is None:
            return False

        wheel, angle = motion
        current = (stamp_ns, wheel, angle)
        previous = self.last_prediction_sample

        if previous is None:
            self.last_prediction_sample = current
            self.trace_filter('READY', stamp_ns, wheel=wheel, angle=angle)
            self.get_logger().info('PREDICTION_READY')
            return True

        if stamp_ns < previous[0]:
            return False

        distance, turn, forward, left, travelled, rotated = body_motion(
            *self.prediction_histories, previous[0], stamp_ns,
        )

        if travelled > 1e-9 or rotated > 1e-9:
            scale = travelled / 0.10 + rotated / math.radians(5.0)
            try:
                self.grid.predict(
                    distance_m=distance,
                    turn_rad=turn,
                    std_xy_m=0.01 * math.sqrt(scale),
                    std_yaw_rad=math.radians(1.0) * math.sqrt(scale),
                    body_displacement=(forward, left),
                )
            except ValueError as error:
                self.motion_fault = str(error)
                self.get_logger().error('PREDICTION_FAULT: ' + str(error))
                return False

            self.trace_filter('PREDICT', stamp_ns, distance=distance, turn=turn,
                              body=[forward,left], travelled=travelled, rotated=rotated,
                              std_xy=.01*math.sqrt(scale), std_yaw=math.radians(1.)*math.sqrt(scale))
            self.get_logger().info(
                f'PREDICTED | ds={distance:.3f} m | '
                f'dyaw={math.degrees(turn):.2f} deg'
            )

        self.last_prediction_sample = current
        return True

    def update_prediction(self):
        if self.motion_fault is not None or self.gyro_bias is None:
            return
        # A consistent immutable snapshot; release the lock before any grid work.
        with self.input_lock:
            wheel_history = tuple(self.wheel_history)
            gyro_history = tuple(self.gyro_history)
            range_history = tuple(self.range_history)
            lane_history = tuple(self.lane_history)
        self.prediction_histories = (wheel_history, gyro_history)
        if len(wheel_history) < 2 or len(gyro_history) < 2:
            return

        now_ns = self.get_clock().now().nanoseconds
        first_ns = max(wheel_history[0][0], gyro_history[0][0])
        latest_ns = min(
            now_ns, wheel_history[-1][0], gyro_history[-1][0]
        )

        if latest_ns < first_ns or now_ns - latest_ns > 500_000_000:
            return

        previous = self.last_prediction_sample
        oldest_ns = first_ns if previous is None else max(first_ns, previous[0])
        events = []

        sources = (
            ('RANGE', range_history, self.last_range_stamp_ns,
             self.last_range_motion),
            ('LANE', lane_history, self.last_lane_stamp_ns,
             self.last_lane_motion),
        )

        if not self.use_range_correction:
            sources = tuple(source for source in sources if source[0] != 'RANGE')

        for kind, history, used_ns, last_motion in sources:
            for msg in reversed(history):
                stamp = msg.header.stamp
                t = stamp.sec * 1_000_000_000 + stamp.nanosec

                if (t <= used_ns or not oldest_ns <= t <= latest_ns
                        or now_ns - t > 500_000_000):
                    continue

                if kind == 'RANGE':
                    z = msg.range
                    valid = (
                        (math.isfinite(z) and 0.02 <= z <= 4.0)
                        or z == math.inf
                    )
                    valid = (
                        valid
                        and msg.header.frame_id == 'ultrasonic_front_link'
                    )
                else:
                    l, r = self.lane_values(msg)
                    valid = (
                        msg.valid and msg.image_width == 640
                        and msg.header.frame_id == 'camera_optical_frame'
                        and math.isfinite(l) and math.isfinite(r)
                        and 0.0 <= l < r <= 639.0
                    )

                if not valid:
                    continue

                motion = self.motion_at(t)
                if motion is None:
                    continue

                if last_motion is not None:
                    ds = motion[0] - last_motion[0]
                    da = motion[1] - last_motion[1]
                    if abs(ds) < 0.02 and abs(da) < math.radians(1.0):
                        continue

                events.append((t, kind, msg, motion))
                break

        for t, kind, msg, motion in sorted(events, key=lambda event: event[0]):
            if not self.predict_to(t):
                return

            if kind == 'RANGE':
                self.last_range_stamp_ns = t
            else:
                self.last_lane_stamp_ns = t

            try:
                if kind == 'RANGE':
                    self.grid.correct_range(msg.range)
                    self.last_range_motion = motion
                    reading = f'z={msg.range:.3f} m'
                else:
                    self.grid.correct_lanes(
                        *self.lane_values(msg)
                    )
                    self.last_lane_motion = motion
                    reading = (
                        f'L={self.lane_values(msg)[0]:.2f}, '
                        f'R={self.lane_values(msg)[1]:.2f}'
                    )
            except ValueError as error:
                self.get_logger().warning(f'{kind}_REJECTED: {error}')
                continue

            self.trace_filter(kind+'_CORRECT', t,
                **({'measured': msg.range} if kind == 'RANGE' else
                   {'left': self.lane_values(msg)[0], 'right': self.lane_values(msg)[1]}))
            x, y, theta = self.grid.most_likely_pose()
            self.get_logger().info(
                f'{kind}_CORRECTED | {reading} | '
                f'x={x:.3f} m, y={y:.3f} m, '
                f'yaw={math.degrees(theta):.1f} deg | '
                f'sum={self.grid.belief.sum():.6f}'
            )

        self.predict_to(latest_ns)


    def capture_posterior(self):
        """Store the completed grid update; sensor reception never waits for this work."""
        if self.last_prediction_sample is None or self.motion_fault is not None:
            return
        x, y, theta, covariance = self.grid.pose_statistics()
        with self.tf_pending_lock:
            self.output_base = (self.last_prediction_sample[0], x, y, theta, covariance)

    def publish_pose(self):
        """Propagate the latest posterior to fresh motion data at the output rate.

        This preview never changes the grid or consumes a measurement twice.
        A posterior older than 1.5 seconds or stale motion still stops output.
        """
        if self.motion_fault is not None:
            return
        with self.tf_pending_lock:
            base = self.output_base
        if base is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        base_ns, x, y, theta, covariance = base
        if not 0 <= now_ns-base_ns <= 1_500_000_000:
            return
        with self.input_lock:
            wheel, gyro = tuple(self.wheel_history), tuple(self.gyro_history)
        if len(wheel)<2 or len(gyro)<2:
            return
        stamp_ns = min(now_ns, wheel[-1][0], gyro[-1][0])
        if (stamp_ns <= self.last_pose_output_ns or now_ns-stamp_ns > 500_000_000
                or base_ns < max(wheel[0][0], gyro[0][0]) or stamp_ns < base_ns):
            return
        _, turn, forward, left, travelled, rotated = body_motion(wheel, gyro, base_ns, stamp_ns)
        c, s = math.cos(theta), math.sin(theta)
        world_dx, world_dy = c*forward-s*left, s*forward+c*left
        jacobian = np.eye(6)
        jacobian[0,5], jacobian[1,5] = -world_dy, world_dx
        cov = jacobian @ np.asarray(covariance).reshape(6,6) @ jacobian.T
        scale = travelled/.10 + rotated/math.radians(5.)
        cov[0,0] += .01**2*scale
        cov[1,1] += .01**2*scale
        cov[5,5] += math.radians(1.)**2*scale
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec = stamp_ns // 1_000_000_000
        msg.header.stamp.nanosec = stamp_ns % 1_000_000_000
        msg.pose.pose.position.x = x+world_dx
        msg.pose.pose.position.y = y+world_dy
        angle = theta+turn
        msg.pose.pose.orientation.z = math.sin(angle/2.)
        msg.pose.pose.orientation.w = math.cos(angle/2.)
        msg.pose.covariance = cov.ravel().tolist()
        self.pose_pub.publish(msg)
        self.last_pose_output_ns = stamp_ns
        with self.tf_pending_lock:
            self.pending_map_pose = msg


    def broadcast_map_odom(self):
        """Hold the latest map correction between localization updates."""
        self.publish_pose()
        if self.motion_fault is not None:
            return
        now_ns = self.get_clock().now().nanoseconds
        with self.tf_pending_lock:
            pending = self.pending_map_pose

        if pending is not None:
            stamp = pending.header.stamp
            pose_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            age_ns = now_ns - pose_ns
            if 0 <= age_ns <= 1_500_000_000:
                try:
                    odom_base = self.tf_buffer.lookup_transform(
                        'odom', 'base_footprint', Time.from_msg(stamp)
                    )
                except TransformException as error:
                    self.get_logger().warning(
                        f'TF_WAIT: {error}', throttle_duration_sec=2.0
                    )
                else:
                    def yaw(q):
                        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
                        if not math.isfinite(norm) or norm < 1e-12:
                            raise ValueError('Invalid transform quaternion')
                        x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
                        return math.atan2(2.0*(w*z + x*y), 1.0 - 2.0*(y*y + z*z))

                    try:
                        if pending.header.frame_id != 'map':
                            raise ValueError('Expected a map-frame pose')
                        pose = pending.pose.pose
                        odom = odom_base.transform
                        angle = yaw(pose.orientation) - yaw(odom.rotation)
                        angle = math.atan2(math.sin(angle), math.cos(angle))
                        c, s = math.cos(angle), math.sin(angle)
                        tx = pose.position.x - c*odom.translation.x + s*odom.translation.y
                        ty = pose.position.y - s*odom.translation.x - c*odom.translation.y
                        if not all(math.isfinite(v) for v in (tx, ty, angle)):
                            raise ValueError('Non-finite map-to-odom correction')
                    except ValueError as error:
                        self.get_logger().warning(f'TF_REJECTED: {error}')
                        with self.tf_pending_lock:
                            if self.pending_map_pose is pending:
                                self.pending_map_pose = None
                    else:
                        first = self.tf_pose_stamp_ns is None
                        self.map_odom_correction = (tx, ty, angle)
                        self.tf_pose_stamp_ns = pose_ns
                        with self.tf_pending_lock:
                            if self.pending_map_pose is pending:
                                self.pending_map_pose = None
                        if first:
                            self.get_logger().info('MAP_ODOM_READY')
            elif age_ns > 1_500_000_000:
                with self.tf_pending_lock:
                    if self.pending_map_pose is pending:
                        self.pending_map_pose = None

        if self.map_odom_correction is None or self.tf_pose_stamp_ns is None:
            return
        if not 0 <= now_ns - self.tf_pose_stamp_ns <= 1_500_000_000:
            return
        try:
            latest = self.tf_buffer.lookup_transform('odom', 'base_footprint', Time())
        except TransformException:
            return
        stamp = latest.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if (stamp_ns <= self.last_tf_stamp_ns
                or not 0 <= stamp_ns - self.tf_pose_stamp_ns <= 1_500_000_000):
            return

        tx, ty, angle = self.map_odom_correction
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.header.stamp = stamp
        transform.transform.translation.x = tx
        transform.transform.translation.y = ty
        transform.transform.rotation.z = math.sin(angle / 2.0)
        transform.transform.rotation.w = math.cos(angle / 2.0)
        self.tf_broadcaster.sendTransform(transform)
        self.last_tf_stamp_ns = stamp_ns

    def report_inputs(self):
        self.update_prediction()
        self.capture_posterior()

        inputs = {
            'odom': self.odom_msg,
            'imu': self.imu_msg,
            'lanes': self.lane_msg,
            'range': self.range_msg,
        }

        missing = [
            name for name, msg in inputs.items()
            if msg is None
        ]

        if missing:
            self.get_logger().info(
                'Waiting for: ' + ', '.join(missing)
            )
            return

        position = self.odom_msg.pose.pose.position

        self.get_logger().info(
            'INPUTS_RECEIVED | '
            f'wheel_x={position.x:.3f} m, '
            f'wheel_y={position.y:.3f} m | '
            f'wheel_travel={self.wheel_distance:.3f} m | '
            f'gyro_z={self.imu_msg.angular_velocity.z:.4f} rad/s | '
            f'gyro_angle={math.degrees(self.gyro_angle):.4f} deg | '
            f'lane_valid={self.lane_msg.valid} | '
            f'range={self.range_msg.range:.3f} m'
        )


def main(args=None):
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO,
    )

    node = MarkovLocalizer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(wait_for_threads=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

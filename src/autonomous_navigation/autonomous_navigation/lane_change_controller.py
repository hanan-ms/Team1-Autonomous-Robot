"""Task 2: follow right, change left, follow left, stop before the second obstacle."""
import math
import heapq
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from rclpy.qos import qos_profile_sensor_data
from autonomous_navigation.motion_controller_node import MotionController


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def make_path(start, forward=1.6, shift=0.4):
    """Quintic S curve plus a straight tail for heading alignment."""
    x0, y0, heading = start
    c, s = math.cos(heading), math.sin(heading)
    local = []
    for i in range(61):
        t = i / 60.0
        y = shift * (10*t**3 - 15*t**4 + 6*t**5)
        local.append((forward*t, y))
    local.extend((forward + 0.02*i, shift) for i in range(1, 41))
    return [(x0+c*x-s*y, y0+s*x+c*y) for x,y in local]


def progress(pose, start):
    x, y, heading = pose
    x0, y0, heading0 = start
    dx, dy = x-x0, y-y0
    c, s = math.cos(heading0), math.sin(heading0)
    return c*dx+s*dy, -s*dx+c*dy, wrap(heading-heading0)


def pursuit(pose, path, index, speed=0.05, lookahead=0.18):
    """Return angular speed and the monotonic nearest-path index."""
    x, y, heading = pose
    index = min(range(index, len(path)),
                key=lambda i: (path[i][0]-x)**2+(path[i][1]-y)**2)
    target = index
    distance = 0.0
    while target < len(path)-1 and distance < lookahead:
        distance += math.hypot(path[target+1][0]-path[target][0],
                               path[target+1][1]-path[target][1])
        target += 1
    dx, dy = path[target][0]-x, path[target][1]-y
    c, s = math.cos(heading), math.sin(heading)
    ahead = c*dx+s*dy
    sideways = -s*dx+c*dy
    distance_squared = dx*dx+dy*dy
    if ahead <= 0.0 or distance_squared < 1e-6:
        raise ValueError('No forward path target remains')
    return 2.0*speed*sideways/distance_squared, index


class RelativePose:
    """Short-term dead reckoning: wheel distance with integrated gyro heading.

    This remains a drifting relative estimate, not map localization. On the
    simulated MPU6050 the local z axis is parallel to the robot's vertical axis.
    Hardware use requires bias calibration and checking sensor mounting first.
    """
    def __init__(self):
        self.gyro_heading = 0.0
        self.previous_imu_time = None
        self.previous_rate = None
        self.previous_wheel_xy = None
        self.previous_wheel_yaw = None
        self.previous_heading = None
        self.initial_yaw = None
        self.pose = None

    def observe_gyro(self, stamp_seconds, rate):
        if not math.isfinite(rate):
            raise ValueError('Non-finite gyro reading')
        if self.previous_imu_time is not None:
            dt = stamp_seconds-self.previous_imu_time
            if dt < 0.0 or dt > 0.5:
                raise ValueError('Gyro timestamp jumped or updates were lost')
            self.gyro_heading += 0.5*(rate+self.previous_rate)*dt
        self.previous_imu_time = stamp_seconds
        self.previous_rate = rate

    def observe_wheels(self, x, y, wheel_yaw):
        if not all(math.isfinite(v) for v in (x,y,wheel_yaw)):
            raise ValueError('Non-finite wheel odometry')
        if self.previous_imu_time is None:
            return
        if self.previous_wheel_xy is None:
            self.initial_yaw = wheel_yaw-self.gyro_heading
            self.pose = (x,y,wheel_yaw)
            self.previous_heading = wheel_yaw
        else:
            dx,dy=x-self.previous_wheel_xy[0],y-self.previous_wheel_xy[1]
            distance=math.hypot(dx,dy)
            if distance > 0.05:
                raise ValueError('Wheel odometry position jumped')
            if dx*math.cos(self.previous_wheel_yaw)+dy*math.sin(self.previous_wheel_yaw)<0:
                distance=-distance
            heading=self.initial_yaw+self.gyro_heading
            mid_heading=self.previous_heading+0.5*wrap(heading-self.previous_heading)
            self.pose=(self.pose[0]+distance*math.cos(mid_heading),
                       self.pose[1]+distance*math.sin(mid_heading),wrap(heading))
            self.previous_heading=heading
        self.previous_wheel_xy=(x,y)
        self.previous_wheel_yaw=wheel_yaw


class StampedBuffer:
    """Hold ahead-of-clock messages until simulated time reaches their header."""
    def __init__(self, limit=512):
        self.pending = []
        self.sequence = 0
        self.limit = limit

    def push(self, kind, msg):
        if len(self.pending) >= self.limit:
            raise ValueError('Sensor timestamp buffer overflow')
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        heapq.heappush(self.pending, (stamp, self.sequence, kind, msg))
        self.sequence += 1

    def pop_ready(self, now_ns):
        while self.pending and self.pending[0][0] <= now_ns:
            _, _, kind, msg = heapq.heappop(self.pending)
            yield kind, msg


def adaptive_follow_speed(distance, error, cruise, approach, trigger=1.5):
    """Reserve braking distance and 0.6 s reaction time before the maneuver."""
    if (not all(math.isfinite(v) for v in (error, cruise, approach, trigger))
            or not 0 < approach <= cruise <= 0.8
            or math.isnan(distance) or distance < 0):
        raise ValueError('Invalid adaptive speed input')
    braking = 0.20  # Below the Gazebo drive's 0.25 m/s^2 deceleration limit.
    reaction = 0.60  # 0.5 s freshness allowance plus controller/bridge time.
    margin = 0.25
    target = cruise
    if math.isfinite(distance):
        available = max(0.0, distance-trigger-margin)
        target = min(target, -braking*reaction + math.sqrt(
            (braking*reaction+approach)**2 + 2*braking*available))
    # Reduce speed when steering needs more than 60% of angular-rate capacity.
    if abs(error) > 1e-9:
        target = min(target, 0.15/(16.0*abs(error)))
    return max(0.0, target)


def slew_speed(previous, target, dt):
    """Limit commanded acceleration and deceleration to 0.20 m/s^2."""
    if not all(math.isfinite(v) and v >= 0 for v in (previous, target, dt)):
        raise ValueError('Invalid speed ramp input')
    step = 0.20*min(dt, 0.10)
    return max(previous-step, min(previous+step, target))


def bounded_turn(speed, rate, rate_limit):
    """Respect 250 rpm wheel limits as well as the selected yaw-rate cap."""
    wheel_linear_limit = 26.17993878*0.03250000181705247
    wheel_rate_limit = max(0.0, (wheel_linear_limit-abs(speed))/0.115)
    limit = min(rate_limit, wheel_rate_limit)
    return max(-limit, min(limit, rate))


class FirstLaneChangeController(MotionController):
    def __init__(self):
        self.sensor_buffer = StampedBuffer()
        super().__init__()
        self.relative_pose = RelativePose()
        self.imu_state = None
        self.estimator_fault = None
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data_raw', self.imu_callback, qos_profile_sensor_data,
        )
        self.declare_parameter('cruise_speed', 0.05)
        self.declare_parameter('lane_change_speed', 0.05)
        self.declare_parameter('adaptive_speed', False)
        self.declare_parameter('experimental_turns', False)
        self.declare_parameter('turn_rate_limit', 0.25)
        self.experimental_turns = bool(self.get_parameter('experimental_turns').value)
        self.declare_parameter('full_route', False)
        self.declare_parameter('finish_distance_m', 10.1)
        self.full_route = bool(self.get_parameter('full_route').value)
        self.finish_distance = float(self.get_parameter('finish_distance_m').value)
        if not math.isfinite(self.finish_distance) or not 9.0 <= self.finish_distance <= 10.2:
            raise ValueError('Finish must be between 9.0 and 10.2 m on the simulated ground')
        self.route_start_pose = None
        self.finish_start_pose = None
        self.completed_lane_changes = 0
        self.adaptive_speed = bool(self.get_parameter('adaptive_speed').value)
        self.forward_speed = float(self.get_parameter('cruise_speed').value)
        self.lane_change_speed = float(self.get_parameter('lane_change_speed').value)
        cruise_limit = 0.80 if self.adaptive_speed else 0.20
        change_limit = 0.80 if self.experimental_turns else (0.12 if self.adaptive_speed else 0.20)
        if (not math.isfinite(self.forward_speed)
                or not 0.0 < self.forward_speed <= cruise_limit
                or not math.isfinite(self.lane_change_speed)
                or not 0.0 < self.lane_change_speed <= change_limit):
            raise ValueError('Speed exceeds the selected test profile limits')
        if self.adaptive_speed and not self.get_parameter('use_sim_time').value:
            raise ValueError('Adaptive high-speed profile is for simulation only')
        turn_limit = float(self.get_parameter('turn_rate_limit').value)
        allowed_turn = 0.80 if self.experimental_turns else 0.25
        if not math.isfinite(turn_limit) or not 0 < turn_limit <= allowed_turn:
            raise ValueError('Yaw rate exceeds the selected profile limit')
        if self.experimental_turns and not self.adaptive_speed:
            raise ValueError('Experimental turn tuning requires the simulation adaptive profile')
        self.max_turn_rate = turn_limit
        self.approach_speed = min(self.forward_speed, max(0.10, self.lane_change_speed))
        self.profile_speed = 0.0
        self.previous_control_ns = None
        self.control_dt = 0.05
        # Scale lane-following steering with speed to preserve commanded curvature.
        self.steering_gain = 0.8 * self.forward_speed / 0.05
        self.change_forward_length = 1.6
        self.lane_shift = 0.4
        self.lookahead = 0.18
        self.change_path = []
        self.path_index = 0
        self.left_observation_count = 0
        self.right_observation_count = 0
        self.get_logger().info(
            (f'TASK2 FULL ROUTE: change left, change right, finish target={self.finish_distance:.2f} m'
             if self.full_route else
             'TASK2 TRACKING TEST: change left, follow left, stop before second obstacle')
        )
        self.get_logger().info(
            f'SPEED_PROFILE: cruise={self.forward_speed:.3f} m/s, '
            f'lane_change={self.lane_change_speed:.3f} m/s, '
            f'adaptive={self.adaptive_speed}, yaw_limit={self.max_turn_rate:.3f}, '
            f'experimental_turns={self.experimental_turns}'
        )

    def follow_command(self, distance, error):
        if not self.adaptive_speed:
            speed, rate = self.forward_speed, -self.steering_gain*error
        else:
            try:
                cruise = self.forward_speed
                # The final straight is too short for a higher speed and its braking reserve.
                if self.full_route and self.completed_lane_changes == 2:
                    cruise = min(cruise, 0.50)
                target = adaptive_follow_speed(
                    distance, error, cruise,
                    min(self.approach_speed, cruise), self.change_start_distance,
                )
                speed = slew_speed(self.profile_speed, target, self.control_dt)
            except ValueError as error:
                self.latch_stop(f'Speed profile fault: {error}')
                return 0.0, 0.0
            rate = -16.0*speed*error
        return speed, self.wheel_safe_turn(speed, rate, 0.25)

    def wheel_safe_turn(self, speed, rate, rate_limit=None):
        measured = abs(self.odom_state.twist.twist.linear.x) if self.odom_state is not None else 0.0
        return bounded_turn(max(abs(speed), measured), rate,
                            min(self.max_turn_rate, rate_limit) if rate_limit is not None else self.max_turn_rate)

    def begin_change(self, direction, pose, distance):
        actual_speed = abs(self.odom_state.twist.twist.linear.x)
        entry_limit = max(0.12, self.lane_change_speed+0.02) if self.experimental_turns else 0.12
        if self.adaptive_speed and (not math.isfinite(actual_speed) or actual_speed > entry_limit):
            self.latch_stop('Too fast at maneuver entry: stopping')
            return False
        # Lane centers are parallel to the known straight-road heading, not a transient yaw error.
        heading = self.route_start_pose[2] if self.full_route and self.route_start_pose else pose[2]
        self.change_start_pose = (pose[0], pose[1], heading)
        shift = self.lane_shift if direction == 'LEFT' else -self.lane_shift
        self.change_path = make_path(self.change_start_pose, self.change_forward_length, shift)
        self.path_index = 0
        if direction == 'LEFT':
            self.left_observation_count = 0
        else:
            self.right_observation_count = 0
        self.state = 'CHANGE_' + direction
        self.get_logger().info(
            f'CHANGE_{direction} started: range={distance:.3f} m; '
            f'relative shift={shift:.3f} m; actual_speed={actual_speed:.3f} m/s'
        )
        return True

    def finish_command(self, pose):
        remaining = self.finish_distance-progress(pose, self.route_start_pose)[0]
        if remaining <= 0.05:
            self.state = 'TRACK_COMPLETE'
            self.latch_stop(
                f'TRACK_COMPLETE: forward={self.finish_distance-remaining:.3f} m; '
                f'changes={self.completed_lane_changes}'
            )
            return 0.0, 0.0
        target = min(self.forward_speed, 0.50, math.sqrt(0.30*max(0.0, remaining-0.04)))
        speed = slew_speed(self.profile_speed, target, self.control_dt)
        _, sideways, _ = progress(pose, self.finish_start_pose)
        heading_error = wrap(pose[2]-self.route_start_pose[2])
        rate = -2.0*heading_error-1.5*sideways
        return speed, self.wheel_safe_turn(speed, rate, 0.25)

    def queue_sensor(self, kind, msg):
        try:
            self.sensor_buffer.push(kind, msg)
        except ValueError as error:
            self.estimator_fault = str(error)

    def obstacle_callback(self, msg):
        self.queue_sensor('obstacle', msg)

    def imu_callback(self, msg):
        self.queue_sensor('imu', msg)

    def odom_callback(self, msg):
        self.queue_sensor('odom', msg)

    def lane_callback(self, msg):
        self.queue_sensor('lane', msg)

    def apply_imu(self, msg):
        self.imu_state = msg
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        try:
            self.relative_pose.observe_gyro(stamp, msg.angular_velocity.z)
        except ValueError as error:
            self.estimator_fault = str(error)

    def apply_odom(self, msg):
        # Keep the original encoder odometry for freshness and diagnostics.
        super().odom_callback(msg)
        position = msg.pose.pose.position
        try:
            self.relative_pose.observe_wheels(position.x, position.y, self.odom_yaw)
        except ValueError as error:
            self.estimator_fault = str(error)

    def apply_lane(self, msg):
        super().lane_callback(msg)
        for side in ('left', 'right'):
            error = getattr(msg, side+'_error_px')
            key = side+'_observation_count'
            good = (msg.valid and msg.image_width > 1 and math.isfinite(error)
                    and abs(error)/(msg.image_width/2.0) <= 0.12)
            setattr(self, key, getattr(self, key)+1 if good else 0)

    def stamp_fresh(self, msg, now):
        if msg is None or now.nanoseconds <= 0:
            return False

        stamp = Time.from_msg(msg.header.stamp)
        age = (now - stamp).nanoseconds / 1e9

        return -0.02 <= age <= self.data_timeout

    def is_fresh(self, msg, now):
        if msg is None or not msg.valid:
            return False

        return self.stamp_fresh(msg, now)

    def odom_pose(self, now):
        if (
            not self.stamp_fresh(self.odom_state, now)
            or not self.stamp_fresh(self.imu_state, now)
            or self.estimator_fault is not None
        ):
            return None

        pose = self.relative_pose.pose
        if pose is None:
            return None

        if any(v is None or not math.isfinite(v) for v in pose):
            return None

        q = self.odom_state.pose.pose.orientation
        norm_squared = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if not 0.9 <= norm_squared <= 1.1:
            return None

        return pose

    def control_step(self):
        command = Twist()
        now = self.get_clock().now()
        self.control_dt = (0.05 if self.previous_control_ns is None else
                           max(0.0, (now.nanoseconds-self.previous_control_ns)/1e9))
        self.previous_control_ns = now.nanoseconds
        # Different bridge topics can arrive before /clock. Retain the previous
        # usable readings and process queued samples in header-time order.
        handlers = {
            'imu': self.apply_imu, 'odom': self.apply_odom,
            'lane': self.apply_lane, 'obstacle': super().obstacle_callback,
        }
        for kind, msg in self.sensor_buffer.pop_ready(now.nanoseconds):
            handlers[kind](msg)
        if self.stop_latched:
            self.cmd_pub.publish(command)
            return

        obstacle_ok = self.is_fresh(self.obstacle_state, now)
        pose = self.odom_pose(now)
        camera_alive = self.stamp_fresh(self.lane_state, now)
        if not obstacle_ok or pose is None or not camera_alive:
            if self.has_moved:
                def describe(msg):
                    if msg is None:
                        return 'missing'

                    stamp = Time.from_msg(msg.header.stamp)
                    age = (now - stamp).nanoseconds / 1e9
                    valid = getattr(msg, 'valid', 'n/a')

                    return f'age={age:.3f}s, valid={valid}'

                self.latch_stop(
                    'Data stop: '
                    f'camera[{describe(self.lane_state)}], '
                    f'odom[{describe(self.odom_state)}], '
                    f'gyro[{describe(self.imu_state)}], '
                    f'range[{describe(self.obstacle_state)}], '
                    f'pose_ok={pose is not None}, '
                    f'fault={self.estimator_fault}'
                )

            self.cmd_pub.publish(command)
            return
        if (self.obstacle_state.obstacle_detected
                or (math.isfinite(self.obstacle_state.distance_m)
                    and self.obstacle_state.distance_m <= 0.8)):
            self.latch_stop('Obstacle too close: stopping')
            self.cmd_pub.publish(command)
            return
        if self.full_route and self.route_start_pose is None:
            self.route_start_pose = pose
        if (self.full_route and self.state == 'FOLLOW_RIGHT_RETURN'
                and self.completed_lane_changes == 2
                and progress(pose, self.route_start_pose)[0] >= min(8.5, self.finish_distance-1.0)):
            self.state = 'FINISH_STRAIGHT'
            self.finish_start_pose = (pose[0], pose[1], self.route_start_pose[2])
            self.get_logger().info('FINISH_STRAIGHT: heading hold and braking to finish')
        if self.state in ('FOLLOW_RIGHT', 'FOLLOW_RIGHT_RETURN'):
            lane_ok = (self.lane_state.valid and self.lane_state.image_width > 1
                       and math.isfinite(self.lane_state.right_error_px))
            if not lane_ok:
                if self.has_moved:
                    self.latch_stop('Lane detection lost while following the right lane')
                self.cmd_pub.publish(command)
                return
            error = self.lane_state.right_error_px/(self.lane_state.image_width/2.0)
            distance = self.obstacle_state.distance_m
            if math.isfinite(distance) and distance <= self.change_start_distance:
                if self.state == 'FOLLOW_RIGHT_RETURN':
                    self.latch_stop('Unexpected obstacle after second lane change: stopping')
                    self.cmd_pub.publish(command)
                    return
                if abs(error) > 0.15:
                    self.latch_stop('Cannot start lane change: right-lane alignment is poor')
                    self.cmd_pub.publish(command)
                    return
                if not self.begin_change('LEFT', pose, distance):
                    self.cmd_pub.publish(command)
                    return
            else:
                command.linear.x, command.angular.z = self.follow_command(distance, error)
        if self.state == 'FOLLOW_LEFT':
            lane_ok = (self.lane_state.valid and self.lane_state.image_width > 1
                       and math.isfinite(self.lane_state.left_error_px))
            if not lane_ok:
                self.latch_stop('Left lane detection lost: stopping')
            else:
                distance = self.obstacle_state.distance_m
                if math.isfinite(distance) and distance <= self.change_start_distance:
                    if self.full_route:
                        error = self.lane_state.left_error_px/(self.lane_state.image_width/2.0)
                        if abs(error) > 0.15:
                            self.latch_stop('Cannot start lane change: left-lane alignment is poor')
                        else:
                            self.begin_change('RIGHT', pose, distance)
                    else:
                        self.change_start_pose = pose
                        self.state = 'READY_CHANGE_RIGHT'
                        self.latch_stop('READY_CHANGE_RIGHT: ' f'range={distance:.3f} m')
                else:
                    error = self.lane_state.left_error_px/(self.lane_state.image_width/2.0)
                    command.linear.x, command.angular.z = self.follow_command(distance, error)
        if self.state in ('CHANGE_LEFT', 'CHANGE_RIGHT'):
            direction = 1 if self.state == 'CHANGE_LEFT' else -1
            forward, sideways, heading_error = progress(pose, self.change_start_pose)
            aligned = (forward >= self.change_forward_length-0.02
                       and abs(sideways-direction*self.lane_shift) <= 0.025
                       and abs(heading_error) <= math.radians(3.0))
            observations = (self.left_observation_count if direction == 1
                            else self.right_observation_count)
            if aligned and self.lane_state.valid and observations >= 3:
                self.completed_lane_changes += 1
                self.state = 'FOLLOW_LEFT' if direction == 1 else 'FOLLOW_RIGHT_RETURN'
                self.get_logger().info('FOLLOW_LEFT: left lane acquired' if direction == 1
                                       else 'FOLLOW_RIGHT_RETURN: right lane acquired')
            elif (forward > self.change_forward_length+0.75
                  or not -0.05 <= direction*sideways <= 0.50):
                self.latch_stop('Lane change limit reached without valid target-lane acquisition')
            else:
                try:
                    turn_rate, self.path_index = pursuit(
                        pose, self.change_path, self.path_index,
                        self.lane_change_speed, self.lookahead)
                    command.linear.x = self.lane_change_speed
                    command.angular.z = self.wheel_safe_turn(command.linear.x, turn_rate)
                except ValueError as error:
                    self.latch_stop(str(error))
        if self.state == 'FINISH_STRAIGHT' and not self.stop_latched:
            command.linear.x, command.angular.z = self.finish_command(pose)
        if self.stop_latched:
            command = Twist()
        self.profile_speed = command.linear.x
        if command.linear.x != 0.0:
            self.has_moved = True
        self.cmd_pub.publish(command)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = FirstLaneChangeController()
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

"""Follow the known Task 2 map using /localization/pose as the only pose source."""
import math
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from autonomous_navigation.motion_controller_node import MotionController
from autonomous_navigation.lane_change_controller import (
    FirstLaneChangeController, make_path, pursuit, slew_speed,
    adaptive_follow_speed, wrap,
)


class MapRouteController(FirstLaneChangeController):
    """Fixed-map route manager and pure pursuit; no ground truth or relative-pose fallback."""
    def __init__(self):
        super().__init__()
        if not self.full_route:
            raise ValueError('Map control requires full_route:=true')
        self.map_state = None
        self.map_fault = None
        self.last_map_stamp = -1
        self.route_start_pose = (0., 0., 0.)
        # A longer target distance smooths fused-pose corrections at the maneuver exit.
        self.lookahead = .30
        self.target_y = -.20
        self.active_path = []
        self.active_index = 0
        self.acquired_count = 0
        self.map_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/localization/pose',
            lambda msg: self.queue_sensor('map', msg), 10,
        )
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '/planning/path', qos)
        self.used_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/control/pose_used', 10,
        )
        self.get_logger().info('CONTROL_POSE_SOURCE: /localization/pose frame=map; route and steering use this pose')

    def apply_odom(self, msg):
        # Wheel velocity and freshness only; wheel position never becomes a control pose.
        self.odom_state = msg

    def apply_imu(self, msg):
        self.imu_state = msg

    def apply_map(self, msg):
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if stamp <= self.last_map_stamp:
            return
        q, p, cov = msg.pose.pose.orientation, msg.pose.pose.position, msg.pose.covariance
        norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        valid = (msg.header.frame_id == 'map'
                 and all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w,*cov))
                 and .9 <= norm <= 1.1
                 and -.2 <= p.x <= 10.7 and abs(p.y) <= .32
                 and 0. <= cov[0] <= .30**2
                 and 0. <= cov[7] <= .20**2
                 and 0. <= cov[35] <= math.radians(15.)**2)
        if not valid:
            self.map_fault = 'Invalid map pose, frame or covariance'
            return
        if self.map_state is not None:
            old = self.map_state.pose.pose.position
            dt = (stamp-self.last_map_stamp)/1e9
            if math.hypot(p.x-old.x,p.y-old.y) > .86*dt+.15:
                self.map_fault = 'Map localization position jumped'
                return
        self.map_state = msg
        self.last_map_stamp = stamp

    def map_pose(self, now):
        if (self.map_fault is not None or self.estimator_fault is not None
                or not self.stamp_fresh(self.map_state, now)
                or not self.stamp_fresh(self.odom_state, now)
                or not self.stamp_fresh(self.imu_state, now)):
            return None
        if not all(math.isfinite(v) for v in (self.odom_state.twist.twist.linear.x,
                self.odom_state.twist.twist.angular.z,self.imu_state.angular_velocity.z)):
            return None
        p, q = self.map_state.pose.pose.position, self.map_state.pose.pose.orientation
        return p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

    def publish_path(self, points):
        self.active_path, self.active_index = list(points), 0
        msg = Path();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
        for i,(x,y) in enumerate(points):
            point=PoseStamped();point.header=msg.header
            point.pose.position.x=float(x);point.pose.position.y=float(y)
            other=points[min(i+1,len(points)-1)] if i<len(points)-1 else points[i-1]
            angle=math.atan2(other[1]-y,other[0]-x) if i<len(points)-1 else math.atan2(y-other[1],x-other[0])
            point.pose.orientation.z=math.sin(angle/2);point.pose.orientation.w=math.cos(angle/2)
            msg.poses.append(point)
        self.path_pub.publish(msg)

    def straight_path(self, pose):
        end=self.finish_distance+.5
        count=max(2,int((end-pose[0])/.05)+1)
        self.publish_path([(pose[0]+(end-pose[0])*i/(count-1),self.target_y) for i in range(count)])

    def start_change(self, direction, pose, distance):
        # Absolute lane targets prevent accumulated relative lane-shift offsets.
        actual=abs(self.odom_state.twist.twist.linear.x)
        limit=max(.12,self.lane_change_speed+.02) if self.experimental_turns else .12
        if self.adaptive_speed and (not math.isfinite(actual) or actual>limit):
            self.latch_stop('Too fast at maneuver entry: stopping');return
        expected_x=4. if direction=='LEFT' else 8.
        if not .8 < expected_x-pose[0] < 2.5:
            self.latch_stop('Map obstacle/route mismatch: stopping');return
        if abs(pose[1]-self.target_y)>.07 or abs(wrap(pose[2]))>math.radians(5.):
            self.latch_stop('Map lane alignment is poor: stopping');return
        self.target_y=.20 if direction=='LEFT' else -.20
        self.change_start_pose=(pose[0],pose[1],0.)
        self.publish_path(make_path(self.change_start_pose,self.change_forward_length,self.target_y-pose[1]))
        self.state='CHANGE_'+direction;self.acquired_count=0
        self.get_logger().info(f'{self.state} started: range={distance:.3f} m; map_start=({pose[0]:.3f},{pose[1]:.3f}); target_y={self.target_y:.3f}')

    def track_command(self, pose, distance, turning=False, finishing=False):
        if turning:
            speed=self.lane_change_speed;lookahead=self.lookahead;cap=None
        else:
            cruise=min(self.forward_speed,.5) if self.completed_lane_changes==2 else self.forward_speed
            target=adaptive_follow_speed(distance,0.,cruise,min(self.approach_speed,cruise),self.change_start_distance) if self.adaptive_speed else cruise
            if finishing:
                remaining=self.finish_distance-pose[0]
                target=min(target,.5,math.sqrt(.30*max(0.,remaining-.01)))
            lookahead=.50;cap=.25
            # Same curvature reservation as camera following, now from map-path geometry.
            curvature,_=pursuit(pose,self.active_path,self.active_index,1.,lookahead)
            if abs(curvature)>1e-9:target=min(target,.15/abs(curvature))
            speed=slew_speed(self.profile_speed,target,self.control_dt) if self.adaptive_speed or finishing else target
        rate,self.active_index=pursuit(pose,self.active_path,self.active_index,speed,lookahead)
        return speed,self.wheel_safe_turn(speed,rate,cap)

    def control_step(self):
        try:self.step()
        except ValueError as error:
            self.latch_stop('Map tracking fault: '+str(error))
            self.cmd_pub.publish(Twist())

    def step(self):
        command=Twist();now=self.get_clock().now()
        self.control_dt=.05 if self.previous_control_ns is None else max(0.,(now.nanoseconds-self.previous_control_ns)/1e9)
        self.previous_control_ns=now.nanoseconds
        handlers={'imu':self.apply_imu,'odom':self.apply_odom,'lane':self.apply_lane,
                  'map':self.apply_map}
        for kind,msg in self.sensor_buffer.pop_ready(now.nanoseconds):
            if kind=='obstacle':MotionController.obstacle_callback(self,msg)
            else:handlers[kind](msg)
        if self.stop_latched:
            self.cmd_pub.publish(command);return
        pose=self.map_pose(now)
        if (pose is None or not self.is_fresh(self.obstacle_state,now)
                or not self.stamp_fresh(self.lane_state,now)):
            if self.has_moved:self.latch_stop('Data stop: fresh map localization, camera, wheel, gyro and range are required; '+str(self.map_fault))
            self.cmd_pub.publish(command);return
        self.used_pose_pub.publish(self.map_state)
        self.get_logger().info(f'MAP_TRACKING: {self.state} x={pose[0]:.3f}, y={pose[1]:.3f}, yaw={math.degrees(pose[2]):.2f} deg', throttle_duration_sec=2.)
        distance=self.obstacle_state.distance_m
        if self.obstacle_state.obstacle_detected or (math.isfinite(distance) and distance<=.8):
            self.latch_stop('Obstacle too close: stopping');self.cmd_pub.publish(command);return
        if not self.active_path:self.straight_path(pose)
        if self.state=='FOLLOW_RIGHT_RETURN' and pose[0]>=8.5:
            self.state='FINISH_STRAIGHT'
            self.get_logger().info('FINISH_STRAIGHT: map path and map finish coordinate')
        if self.state in ('FOLLOW_RIGHT','FOLLOW_LEFT','FOLLOW_RIGHT_RETURN'):
            if not self.lane_state.valid:
                self.latch_stop('Lane detection lost while following map route')
            elif math.isfinite(distance) and distance<=self.change_start_distance:
                if self.state=='FOLLOW_RIGHT_RETURN':self.latch_stop('Unexpected obstacle after second lane change')
                else:self.start_change('LEFT' if self.state=='FOLLOW_RIGHT' else 'RIGHT',pose,distance)
            else:
                command.linear.x,command.angular.z=self.track_command(pose,distance)
        if self.state in ('CHANGE_LEFT','CHANGE_RIGHT') and not self.stop_latched:
            aligned=(pose[0]-self.change_start_pose[0]>=self.change_forward_length-.02
                     and abs(pose[1]-self.target_y)<=.025 and abs(wrap(pose[2]))<=math.radians(3.)
                     and abs(self.imu_state.angular_velocity.z)<=.06)
            self.acquired_count=self.acquired_count+1 if aligned and self.lane_state.valid else 0
            if self.acquired_count>=3:
                self.completed_lane_changes+=1
                self.state='FOLLOW_LEFT' if self.target_y>0 else 'FOLLOW_RIGHT_RETURN'
                self.straight_path(pose)
                self.get_logger().info('FOLLOW_LEFT: left lane acquired' if self.target_y>0 else 'FOLLOW_RIGHT_RETURN: right lane acquired')
            elif (pose[0]-self.change_start_pose[0]>self.change_forward_length+.75
                  or not -.30<=pose[1]<=.30):
                self.latch_stop('Lane change limit reached without map target-lane acquisition')
            else:command.linear.x,command.angular.z=self.track_command(pose,distance,turning=True)
        if self.state=='FINISH_STRAIGHT' and not self.stop_latched:
            if pose[0]>=self.finish_distance-.02:
                self.state='TRACK_COMPLETE';self.latch_stop(f'TRACK_COMPLETE: map_x={pose[0]:.3f}; changes={self.completed_lane_changes}')
            else:command.linear.x,command.angular.z=self.track_command(pose,distance,finishing=True)
        if self.stop_latched:command=Twist()
        self.profile_speed=command.linear.x
        if command.linear.x!=0.:self.has_moved=True
        self.cmd_pub.publish(command)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=MapRouteController()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node.stop();rclpy.spin_once(node,timeout_sec=.1)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()

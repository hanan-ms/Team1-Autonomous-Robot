"""Follow the centre of the 0.4 m Task 1 lane using the fused map pose."""
import math,heapq
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu
from autonomous_interfaces.msg import SingleLaneState, ObstacleState


def steering(pose,speed,lookahead=.5):
    x,y,theta=pose;c,s=math.cos(theta),math.sin(theta)
    ahead=c*lookahead-s*y;side=-s*lookahead-c*y
    if ahead<=0:raise ValueError('No forward path target')
    rate=2*speed*side/(lookahead*lookahead+y*y)
    wheel_limit=26.17993878*.03250000181705247
    limit=min(.25,max(0.,(wheel_limit-abs(speed))/.115))
    return max(-limit,min(limit,rate))


class Task1Controller(Node):
    def __init__(self):
        super().__init__('task1_controller')
        self.declare_parameter('cruise_speed',.8);self.declare_parameter('finish_x',10.1)
        self.cruise=float(self.get_parameter('cruise_speed').value)
        self.finish=float(self.get_parameter('finish_x').value)
        if not 0<self.cruise<=.8 or not 10.<=self.finish<=10.2:raise ValueError('Task 1 speed/finish outside validated simulation bounds')
        if self.cruise>.2 and not self.get_parameter('use_sim_time').value:raise ValueError('High-speed profile is simulation only')
        self.data={};self.pending=[];self.seq=0;self.profile=0.;self.previous_ns=None
        self.has_moved=False;self.stopped=False;self.state='WAITING';self.fault=None;self.previous_pose=None
        self.pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.used=self.create_publisher(PoseWithCovarianceStamped,'/control/pose_used',10)
        self.path_pub=self.create_publisher(Path,'/planning/path',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.subs=[]
        for typ,topic,key,qos in [(PoseWithCovarianceStamped,'/localization/pose','pose',10),
            (SingleLaneState,'/task1/lane','lane',10),(Odometry,'/odom','odom',10),
            (Imu,'/imu/data_raw','imu',qos_profile_sensor_data),
            (ObstacleState,'/perception/obstacles','obstacle',10)]:
            self.subs.append(self.create_subscription(typ,topic,lambda m,k=key:self.receive(k,m),qos))
        self.timer=self.create_timer(.05,self.step)
        self.get_logger().info(f'TASK1_CONTROL: map centre y=0, finish={self.finish:.2f}, cruise_limit={self.cruise:.2f}; all sensors required')
    @staticmethod
    def stamp(msg):return msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
    def receive(self,key,msg):
        if len(self.pending)>=512:self.fault='Input timestamp buffer overflow';return
        heapq.heappush(self.pending,(self.stamp(msg),self.seq,key,msg));self.seq+=1
    def stop(self,reason):
        if not self.stopped:self.get_logger().warning(reason)
        self.stopped=True;self.pub.publish(Twist())
    def fresh(self,key,now):return key in self.data and 0<=now-self.stamp(self.data[key])<=500_000_000
    def pose(self,now):
        if not self.fresh('pose',now):return None
        m=self.data['pose'];p,q,cov=m.pose.pose.position,m.pose.pose.orientation,m.pose.covariance
        if (m.header.frame_id!='map' or not all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w,*cov))
            or not .9<=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<=1.1
            or not -.2<=p.x<=10.7 or abs(p.y)>.12
            or not 0<=cov[0]<=.50**2 or not 0<=cov[7]<=.20**2
            or not 0<=cov[35]<=math.radians(15)**2):return None
        t=self.stamp(m)
        if self.previous_pose is not None:
            old_t,old_x,old_y=self.previous_pose
            if t<old_t or math.hypot(p.x-old_x,p.y-old_y)>.86*(t-old_t)/1e9+.15:return None
        self.previous_pose=(t,p.x,p.y)
        angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        # Inflated footprint must remain between the inner tape edges at +/-0.19 m.
        corner_y=[p.y+math.sin(angle)*x+math.cos(angle)*y for x,y in [(-.066,-.139),(.223,-.139),(.223,.139),(-.066,.139)]]
        if max(abs(value) for value in corner_y)>.19:return None
        return p.x,p.y,angle
    def publish_path(self):
        out=Path();out.header.frame_id='map';out.header.stamp=self.get_clock().now().to_msg()
        for i in range(214):
            p=PoseStamped();p.header=out.header;p.pose.position.x=(self.finish+.5)*i/213;p.pose.orientation.w=1.;out.poses.append(p)
        self.path_pub.publish(out)
    def step(self):
        now=self.get_clock().now().nanoseconds
        dt=.05 if self.previous_ns is None else max(0.,min(.1,(now-self.previous_ns)/1e9));self.previous_ns=now
        while self.pending and self.pending[0][0]<=now:
            _,_,key,msg=heapq.heappop(self.pending)
            if key not in self.data or self.stamp(msg)>=self.stamp(self.data[key]):self.data[key]=msg
        if self.stopped:self.pub.publish(Twist());return
        pose=self.pose(now)
        good=(pose is not None and self.fault is None and all(self.fresh(k,now) for k in ('lane','odom','imu','obstacle')))
        if good:
            obstacle=self.data['obstacle'];good=obstacle.valid and not math.isnan(obstacle.distance_m) and obstacle.distance_m>=0
            good=good and all(math.isfinite(v) for v in (self.data['odom'].twist.twist.linear.x,self.data['imu'].angular_velocity.z))
        if not good:
            if self.has_moved:self.stop('TASK1_DATA_STOP: fresh valid localization and all sensor inputs required')
            else:self.pub.publish(Twist())
            return
        self.used.publish(self.data['pose'])
        if obstacle.obstacle_detected or obstacle.distance_m<=.8:self.stop('TASK1_OBSTACLE_STOP: obstacle too close');return
        if pose[0]<8.5 and not self.data['lane'].valid:
            if self.has_moved:self.stop('TASK1_LANE_STOP: boundaries missing before final section')
            else:self.pub.publish(Twist())
            return
        if self.state=='WAITING':self.publish_path();self.state='FOLLOW_CENTRE'
        if pose[0]>=8.5:self.state='FINISH'
        if pose[0]>=self.finish-.02:
            self.state='COMPLETE';self.stop(f'TASK1_COMPLETE: map_x={pose[0]:.3f}');return
        remaining=self.finish-pose[0]
        target=min(self.cruise,math.sqrt(.30*max(0.,remaining-.01)))
        try:
            # Use the unclipped straight-line geometry for curvature-based speed limiting.
            raw_curvature=2*(-math.sin(pose[2])*.5-math.cos(pose[2])*pose[1])/(.25+pose[1]**2)
            if abs(raw_curvature)>1e-9:target=min(target,.15/abs(raw_curvature))
            speed=max(self.profile-.2*dt,min(self.profile+.2*dt,target))
            command=Twist();command.linear.x=speed
            measured=abs(self.data['odom'].twist.twist.linear.x)
            rate=steering(pose,speed)
            limit=min(.25,max(0.,(26.17993878*.03250000181705247-max(speed,measured))/.115))
            command.angular.z=max(-limit,min(limit,rate))
        except ValueError as error:self.stop('TASK1_TRACKING_STOP: '+str(error));return
        self.profile=speed;self.has_moved|=speed>0;self.pub.publish(command)
        self.get_logger().info(f'TASK1_TRACK: {self.state} x={pose[0]:.3f}, y={pose[1]:.3f}, yaw={math.degrees(pose[2]):.2f}, speed={speed:.3f}',throttle_duration_sec=2.)


def main(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO);node=Task1Controller()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.pub.publish(Twist());node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()

"""Exit successfully only when a task's calibrated localization and sensing are ready."""
import math,time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from autonomous_interfaces.msg import LaneState,SingleLaneState,ObstacleState
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException


class StartupGate(Node):
    def __init__(self):
        super().__init__('startup_gate')
        self.declare_parameter('task',1);self.task=int(self.get_parameter('task').value)
        self.data={};self.stable=0;self.last_stamp=-1
        self.buffer=Buffer(node=self);self.listener=TransformListener(self.buffer,self)
        self.subs=[]
        for typ,topic,key,qos in [(PoseWithCovarianceStamped,'/localization/pose','pose',10),
            (Odometry,'/odom','odom',10),(Imu,'/imu/data_raw','imu',qos_profile_sensor_data),
            (ObstacleState,'/perception/obstacles','obstacle',10),
            (SingleLaneState if self.task==1 else LaneState,'/task1/lane' if self.task==1 else '/perception/lanes','lane',10)]:
            self.subs.append(self.create_subscription(typ,topic,lambda m,k=key:self.data.__setitem__(k,m),qos))
    def ready(self):
        if len(self.data)!=5:return False
        now=self.get_clock().now().nanoseconds
        if now<=0:return False
        for msg in self.data.values():
            stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
            if not -20_000_000<=now-stamp<=500_000_000:return False
        m=self.data['pose'];p,q=m.pose.pose.position,m.pose.pose.orientation
        heading=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        target=0. if self.task==1 else -.17
        if (m.header.frame_id!='map' or not all(math.isfinite(v) for v in (p.x,p.y,heading))
            or abs(p.x)>.05 or abs(p.y-target)>.04 or abs(heading)>math.radians(3.)
            or not self.data['lane'].valid or not self.data['obstacle'].valid
            or self.data['obstacle'].obstacle_detected or self.data['obstacle'].distance_m<=.8
            or abs(self.data['odom'].twist.twist.linear.x)>.005):return False
        try:transform=self.buffer.lookup_transform('map','base_footprint',Time())
        except TransformException:return False
        t=transform.header.stamp.sec*1_000_000_000+transform.header.stamp.nanosec
        if not -20_000_000<=now-t<=500_000_000:return False
        stamp=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec
        if stamp>self.last_stamp:self.stable+=1;self.last_stamp=stamp
        return self.stable>=3


def main(args=None):
    rclpy.init(args=args);node=StartupGate();passed=False;deadline=time.monotonic()+180
    node.get_logger().info('Waiting for calibrated fused pose, TF and fresh stationary sensor data')
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if node.ready():passed=True;break
        if passed:node.get_logger().info('STACK_READY: starting the task controller')
        else:node.get_logger().error('STACK_NOT_READY: startup timed out; controller will not start')
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    raise SystemExit(0 if passed else 1)

if __name__=='__main__':main()

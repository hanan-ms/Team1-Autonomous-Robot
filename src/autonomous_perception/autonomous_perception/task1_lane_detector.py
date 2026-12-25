"""Camera observation of the two black tape boundaries of the single Task 1 lane."""
import os
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from autonomous_interfaces.msg import SingleLaneState


def detect_boundaries(frame):
    height,width=frame.shape[:2]
    scan=int(.70*height)+int(.5*(int(.95*height)-int(.70*height)))
    hsv=cv2.cvtColor(frame[max(0,scan-2):scan+3],cv2.COLOR_BGR2HSV)
    mask=cv2.inRange(hsv,(0,0,0),(179,80,80))
    columns=np.flatnonzero(np.any(mask>0,axis=0))
    edges=[]
    if len(columns):
        for group in np.split(columns,np.where(np.diff(columns)>2)[0]+1):
            if 2<=group[-1]-group[0]+1<=40:edges.append(float(group.mean()))
    valid=len(edges)==2 and .15*width<=edges[-1]-edges[0]<=.65*width
    return edges if valid else None,scan


class SingleLaneDetector(Node):
    def __init__(self):
        super().__init__('task1_lane_detector')
        self.bridge=CvBridge()
        self.pub=self.create_publisher(SingleLaneState,'/task1/lane',10)
        self.debug=self.create_publisher(Image,'/task1/lane_debug',1)
        self.sub=self.create_subscription(Image,'/camera/image_raw',self.receive,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    def receive(self,msg):
        try:frame=self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
        except CvBridgeError as error:self.get_logger().warning(str(error));return
        edges,row=detect_boundaries(frame)
        out=SingleLaneState();out.header=msg.header;out.image_width=frame.shape[1];out.valid=edges is not None
        if out.valid:
            out.left_boundary_px,out.right_boundary_px=edges
            out.center_px=sum(edges)/2.;out.error_px=out.center_px-(out.image_width-1)/2.
        else:
            out.left_boundary_px=out.right_boundary_px=out.center_px=out.error_px=float('nan')
        self.pub.publish(out)
        if self.debug.get_subscription_count():
            image=frame.copy();cv2.line(image,(0,row),(out.image_width-1,row),(255,100,0),1)
            for x in edges or []:cv2.circle(image,(round(x),row),4,(0,0,255),-1)
            text=f'TASK1 center_error={out.error_px:.1f}px' if out.valid else 'TASK1 INVALID: two boundaries required'
            if out.valid:cv2.circle(image,(round(out.center_px),row),6,(0,255,255),-1)
            cv2.putText(image,text,(10,30),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,255),1)
            debug=self.bridge.cv2_to_imgmsg(image,encoding='bgr8');debug.header=msg.header;self.debug.publish(debug)


def main(args=None):
    os.environ.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE',str(Path(__file__).with_name('fastdds_large_data.xml')))
    rclpy.init(args=args);node=SingleLaneDetector()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()

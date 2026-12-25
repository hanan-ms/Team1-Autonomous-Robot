"""Task 1 wheel/gyro prediction and camera boundary correction; no artificial range landmarks."""
import math
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from autonomous_interfaces.msg import SingleLaneState
from autonomous_localization.markov_localizer import MarkovLocalizer
from autonomous_localization.belief_grid import BeliefGrid
from autonomous_localization.lane_model import (
    FX,FY,CX,CY,SCAN_ROW,CAMERA_X,CAMERA_Y,CAMERA_Z,CAMERA_PITCH,TAPE_Z,
)


def expected_single_boundaries(x,y,theta):
    """Pixel coordinates of the y=+/-0.2 m tapes at the detector's scan row.

    A boundary-centre observation does not supply a line endpoint measurement.
    The parallel-line model therefore deliberately does not constrain x.
    """
    x,y,theta=np.broadcast_arrays(x,y,theta)
    pitch=-.00420084;cb,sb=np.cos(pitch),np.sin(pitch)
    offset=cb*CAMERA_X+sb*CAMERA_Z;height=-sb*CAMERA_X+cb*CAMERA_Z
    c,s=np.cos(theta),np.sin(theta);cy=y+s*offset+c*CAMERA_Y
    total_pitch=pitch+CAMERA_PITCH;ray=(SCAN_ROW-CY)/FY
    ahead=np.cos(total_pitch)-ray*np.sin(total_pitch)
    vertical=-np.sin(total_pitch)-ray*np.cos(total_pitch)
    depth=(TAPE_Z-height)/vertical
    safe=np.where(c>1e-6,c,1.)
    pixels=CX+FX*(cy[...,None]+depth*ahead*s[...,None]-np.array([.2,-.2]))/(depth*safe[...,None])
    visible=(c>1e-6)&np.all((pixels>=0)&(pixels<=639),axis=-1)
    return np.where(visible,pixels[...,0],np.nan),np.where(visible,pixels[...,1],np.nan)


class SingleLaneGrid(BeliefGrid):
    def __init__(self,initial_x=0.,initial_y=0.,initial_yaw_deg=0.):
        super().__init__(initial_x,initial_y,initial_yaw_deg)
        self.range_prediction=None
        self.lane_left_prediction,self.lane_right_prediction=expected_single_boundaries(self.X,self.Y,self.THETA)
    def correct_range(self,*args,**kwargs):
        raise ValueError('Task 1 range is obstacle safety data, not an absolute map landmark')


class Task1Localizer(MarkovLocalizer):
    node_name='task1_localizer'
    grid_type=SingleLaneGrid
    lane_type=SingleLaneState
    lane_topic='/task1/lane'
    default_initial_y=0.
    use_range_correction=False
    def lane_values(self,msg):return msg.left_boundary_px,msg.right_boundary_px


def main(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    node=Task1Localizer();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    node.get_logger().info('TASK1_LOCALIZATION: wheel+gyro prediction, two camera boundaries; range used by obstacle safety')
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:
        executor.shutdown(wait_for_threads=True);node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()

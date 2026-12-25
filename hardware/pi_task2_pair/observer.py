"""Parallel Markov observer. World y = 0 at initial lane, positive left."""
import math, time
from collections import deque
import numpy as np

def parallel(obs, model):
    """Check both scan ranges for near-parallel lane geometry."""
    return geometry_reason(obs,model)=='ok'

def geometry_reason(obs,model):
    if obs.paired<9:return 'pairs<9'
    if not obs.bounds:return 'edges'
    l,r=obs.bounds
    center,width=model
    offset=((l+r)/2-center)/width
    if not (0<=l<r<640 and 360<r-l<475 and abs((r-l)/width-1)<.08):return 'width'
    if not max(abs(obs.near),abs(obs.far))<=.10:return 'offset'
    if not abs(obs.near-obs.far)<=.025:return 'tilt'
    if not abs(offset-obs.near)<=.02:return 'midpoint'
    return 'ok'

def stamp(m):
    return m.header.stamp.sec + 1e-9*m.header.stamp.nanosec

class Filter:
    def __init__(self, update, projection=(334.05,417.6), straight=False):
        self.update = update
        self.projection = projection
        self.y = np.arange(-250,651)*.001
        self.belief = np.exp(-.5*(self.y/.05)**2)
        self.belief /= self.belief.sum()
        self.d = self.a = self.x = self.t = self.cam = 0.
        self.count = self.predictions = 0
        self.straight = straight
        self.images = deque(maxlen=6)
        self.confirmed = False
        self.assisted = 0
        self.reason = 'startup'

    def remember(self,t,obs):
        # Retain source geometry for the asynchronous ROS callback by timestamp.
        if self.straight:
            self.images.append((t,obs))

    def supported(self,t,l,r):
        if not self.straight:
            return False
        items=[(s,o) for s,o in self.images if s<=t][-3:]
        if len(items)!=3 or items[-1][0]!=t:
            return False
        if not all(parallel(o,self.projection) for s,o in items):
            return False
        if any(abs(a-b)>.1 for a,b in zip(items[-1][1].bounds,(l,r))):
            return False
        return all(.025<=b-a<=.15 and abs(u.near-v.near)<=.035
                   for (a,u),(b,v) in zip(items,items[1:]))

    def verified(self,now,yaw,obs):
        return (self.confirmed and abs(yaw)<=4 and -.05<=now-self.cam<=.22
                and parallel(obs,self.projection))

    def motion(self, t, left, right, yaw):
        if t<=self.t or not all(map(math.isfinite,(t,left,right,yaw))):
            return
        d = (left+right)*.5
        ds,h = d-self.d,(yaw+self.a)*.5
        if abs(ds)>.30 or (self.t and t-self.t>.6):
            raise ValueError("Motion gap")
        self.x += ds*math.cos(h)
        p = np.interp(self.y-ds*math.sin(h),self.y,self.belief,left=0,right=0)
        # Symmetric transition uncertainty over neighboring millimetre bins.
        p = np.convolve(p,[.08,.24,.36,.24,.08],"same")
        total = p.sum()
        if not total>0:
            raise ValueError("Markov outside grid")
        self.belief = p/total
        self.t,self.d,self.a = t,d,yaw
        self.predictions += 1

    def camera(self,t,l,r,lane):
        if not (0<=l<r<640 and 360<r-l<475):
            self.reason='bounds'
            return
        if not t-self.cam>=.12:
            return
        if self.t and abs(t-self.t)>.17:
            self.reason='timing'
            return
        # The IMU measures change from launch, not the lane tangent. Only
        # consider larger changes on straight roads with independent image checks.
        wide = abs(self.a)>math.radians(2) if self.straight else abs(self.a)>.035
        if wide and (lane!=0 or abs(self.a)>math.radians(4)
                     or abs(t-self.t)>.12 or not self.supported(t,l,r)):
            self.reason='angle_or_geometry'
            return
        # Approximation from the stationary tests at image row 396. Only near parallel.
        center,width = self.projection
        # Keep the calibrated px/m scale and centre. On a verified straight
        # stretch, treat small spacing changes as a nuisance measurement.
        span = width
        if (self.straight and lane==0 and abs((r-l)/width-1)<=.06
                and self.supported(t,l,r)):
            span = r-l
        mid = center+width*(self.y-lane*.4)/.4
        self.lane_left_prediction = mid-span/2
        self.lane_right_prediction = mid+span/2
        if wide and abs(((l+r)/2-center)*.4/width-self.summary()[0])>.04:
            self.reason='position_conflict'
            return
        self.update(self,l,r,sigma_px=26. if wide else 18.)
        self.confirmed = wide
        self.assisted += int(wide)
        self.reason = 'parallel' if wide else 'normal'
        self.count += 1
        self.cam = t

    def summary(self):
        v = float(self.y@self.belief)
        sd = math.sqrt(float((self.y-v)**2@self.belief))
        return v,sd

class Observer:
    def __init__(self,node,q):
        from autonomous_localization.belief_grid import BeliefGrid
        from autonomous_interfaces.msg import SingleLaneState
        from geometry_msgs.msg import Vector3Stamped, PoseStamped
        self.grid = Filter(BeliefGrid.correct_lanes)
        self.msg = PoseStamped
        self.pub = node.create_publisher(PoseStamped,"/track/markov_pose",q)
        node.create_subscription(Vector3Stamped,"/track/wheels_yaw",self.move,q)
        for i in (0,1):
            node.create_subscription(SingleLaneState,"/track/lane"+str(i),
                                     lambda m,k=i:self.lane(m,k),q)

    def lane(self,m,k):
        if m.valid and m.image_width==640 and -.05<=time.time()-stamp(m)<.24:
            self.grid.camera(stamp(m),m.left_boundary_px,m.right_boundary_px,k)

    def move(self,m):
        if not -.05<=time.time()-stamp(m)<.25:
            return
        g = self.grid
        g.motion(stamp(m),m.vector.x,m.vector.y,m.vector.z)
        out = self.msg()
        out.header.stamp = m.header.stamp
        out.header.frame_id = "track_start"
        out.pose.position.x = g.x
        out.pose.position.y = g.summary()[0]
        out.pose.orientation.z = math.sin(g.a/2)
        out.pose.orientation.w = math.cos(g.a/2)
        self.pub.publish(out)

"""Differential-drive plant and mocked ROS/GPIO for the real control loop."""
import sys,math,struct,io,contextlib
from collections import deque
from types import SimpleNamespace as NS
from inspect import signature
from unittest.mock import patch
import numpy as np
import live


def like(grid,l,r,sigma_px):
    # Same likelihood form as the SPAN offline harness.
    a=(grid.lane_left_prediction-l)/sigma_px
    b=(grid.lane_right_prediction-r)/sigma_px
    grid.belief*=.95*np.exp(-(a*a-a*b+b*b)/1.5)/(2*math.pi*sigma_px**2*math.sqrt(.75))+.1/640**2
    grid.belief/=grid.belief.sum()


def header(t):
    return NS(stamp=NS(sec=int(t),nanosec=round((t-int(t))*1e9)))


def margin(x,y,h,obstacles,width):
    """Smallest sampled separating gap, nonpositive on body contact.

    Body spans -6 to +22 cm along the chassis and +/-13.25 cm across.
    Project both rectangles onto the four possible separating axes.
    """
    c,s=math.cos(h),math.sin(h)
    x,y=x+.08*c,y+.08*s
    a,b=.14,.1325
    length,half=.125,.5*width
    side=a*abs(s)+b*abs(c)
    room=min(y+.20-side,.60-y-side)
    for u,v in obstacles:
        dx,dy=u-x,v-y
        room=min(room,max(abs(dx)-length-a*abs(c)-b*abs(s),
                          abs(dy)-half-side,
                          abs(c*dx+s*dy)-a-length*abs(c)-half*abs(s),
                          abs(c*dy-s*dx)-b-length*abs(s)-half*abs(c)))
    return room


class Sim:
    def __init__(self,bias=0.,track=.23,drift=0.,vscale=.0077,width=.24,angle=0.,
                 y=0.,tape=10.2,fault='',at=.3,focal=512,first=70,noise=0):
        self.bias,self.track,self.drift,self.vscale=bias,track,drift,vscale
        self.fault,self.at,self.tape,self.width=fault,at,tape,width
        self.focal,self.first,self.noise=focal,first,noise
        self.obstacles=[(4.,0.),(8.,.40)]
        self.rng=np.random.default_rng(34)
        self.y,self.h=y,math.radians(angle)
        self.x=self.l=self.r=self.vl=self.vr=self.z=0.
        self.t=self.next=self.ping=100.
        self.start=self.cut=None
        self.topics={}
        self.pending=deque()
        self.commands=[]
        self.poses=[]
        self.history=[]
        self.pose_queue=deque(maxlen=120)
        self.published=0
        self.clearance=1.

    @property
    def moving(self):return self.start is not None and self.cut is None

    def issue(self):return self.fault if self.x>=self.at else ''

    def poll(self):
        if self.t<self.ping:return None
        self.ping=self.t+.09
        fault=self.issue()
        if fault=='unplugged':return (self.t,None)
        if fault=='no_stream':return None
        if fault=='absent':return self.t,math.inf
        if fault=='too_close':return self.t,.50
        if fault=='stuck':return self.t,2.11
        if fault=='early':return self.t,2.16-(self.x-self.at)
        ox=self.x+.2123*math.cos(self.h)
        oy=self.y+.2123*math.sin(self.h)
        best=math.inf
        for x,y in self.obstacles:
            # Intersection with the obstacle's front face (25 cm long).
            dx=x-.125-ox
            if dx<=0:continue
            lo=oy+dx*math.tan(self.h-math.radians(7.5))
            hi=oy+dx*math.tan(self.h+math.radians(7.5))
            if hi>=y-self.width/2 and lo<=y+self.width/2 and dx<=4:
                best=min(best,dx/math.cos(self.h))
        return self.t,round(best,2) if best<4 else math.inf

    def frame(self,y,h,issue):
        pixels=np.full((480,640),175,np.uint8)
        i=np.arange(int(4.8*self.first),437)
        scale=420+10.2*((i-2)/4.8-82)
        ahead=self.focal*.4/scale
        for j,b in enumerate((-.2,.2,.6)):
            if issue=='no_third' and j==2:continue
            along=self.x+.145*math.cos(h)+(ahead+(y+.145*math.sin(h)-b)*math.sin(h))/math.cos(h)
            ix=np.rint(319.5+self.focal*math.tan(h)+(y+.145*math.sin(h)-b)*scale/(.4*math.cos(h))).astype(int)
            valid=(ix>=9)&(ix<631)&(along<self.tape)
            pixels[i[valid,None],ix[valid,None]+np.arange(-8,9)]=131 if issue=='weak' else 35
        if issue=='blank':pixels[:]=173
        if issue=='black':pixels[:]=0
        if self.noise:
            area=pixels[300:440]
            area[:]=np.clip(area+self.rng.normal(0,self.noise,area.shape),0,255)
        return NS(width=640,height=480,step=640,encoding='mono8',data=pixels.tobytes())

    def sleep(self,dt):
        self.t+=dt
        if self.start is None:return
        _,l,r=self.commands[-1]
        if self.cut is not None:l=r=0
        k=1-math.exp(-dt/.08)
        self.vl+=k*(l*self.vscale*(1+self.bias)-self.vl)
        self.vr+=k*(r*self.vscale-self.vr)
        self.z=(self.vr-self.vl)/self.track
        self.h+=self.z*dt
        self.l+=self.vl*dt
        self.r+=self.vr*dt
        self.x+=.5*(self.vl+self.vr)*dt*math.cos(self.h)
        self.y+=.5*(self.vl+self.vr)*dt*math.sin(self.h)
        self.pose_queue.append((self.t,self.y,self.h))
        self.clearance=min(self.clearance,margin(self.x,self.y,self.h,self.obstacles,self.width))

    def spin_once(self,timeout_sec):
        if not self.pending:self.sleep(timeout_sec)
        if self.t>=self.next:
            self.next=self.t+.064
            issue=self.issue()
            if issue!='lost':
                delay=.30 if issue=='stale' else .035
                y,h=self.y,self.h
                for t,u,v in reversed(self.pose_queue):
                    if t<=self.t-delay:
                        y,h=u,v
                        break
                m=self.frame(y,h,issue)
                m.header=header(self.t-delay)
                self.pending.append((self.topics['/camera/image_raw'],m))
        if self.pending:
            fn,x=self.pending.popleft()
            fn(x)

    def create_subscription(self,msg,key,fn,q):
        signature(fn).bind(object())
        self.topics[key]=fn

    def create_publisher(self,msg,key,q):
        def publish(m):
            if key=='/track/sonar':self.published+=1
            if key in self.topics:
                if not (self.moving and self.issue()=='markov' and key.startswith('/track/lane')):
                    self.pending.append((self.topics[key],m))
            elif key=='/track/markov_pose':
                self.poses.append(m.pose.position.y)
        return NS(publish=publish)

    def get_clock(self):return NS(now=lambda:NS(to_msg=lambda:header(self.t).stamp))
    def count_publishers(self,key):return 1
    def get_node_names(self):return ['track_driver','track_markov']
    def add_node(self,node):pass
    def read_byte_data(self,*args):return 0x74
    def write_byte_data(self,*args):pass

    def read_i2c_block_data(self,addr,reg,count):
        if addr==0x68:
            if self.issue()=='gyro':raise OSError(121,'IMU')
            return struct.pack('>h',round(131*(math.degrees(self.z)-1+(self.drift if self.moving else 0))))
        if self.issue()=='stall':return bytes(16)
        return struct.pack('<4i',round(self.l*7031),0,round(-7071*self.r),0)

    def send(self,cmd):
        if not self.moving:self.start=self.t
        if self.commands and cmd[0]-self.commands[-1][0]<.019:
            raise AssertionError('control clock did not advance')
        self.commands.append(cmd)
        self.history.append((self.x,self.y,self.h))


    @contextlib.contextmanager
    def motor_context(self):
        try:yield self
        finally:self.cut=self.x

    def run(self,*argv,reply=None):
        args=live.options(list(argv))
        if reply is None:reply='GO'+str(args.pwm)
        ros={'rclpy':NS(create_node=lambda name:self,ok=lambda:True),
             'rclpy.executors':NS(SingleThreadedExecutor=lambda:self),
             'rclpy.qos':NS(QoSProfile=NS,ReliabilityPolicy=NS(BEST_EFFORT=0)),
             'geometry_msgs.msg':NS(Vector3Stamped=lambda:NS(header=NS(),vector=NS()),
                PoseStamped=lambda:NS(header=NS(),pose=NS(position=NS(),orientation=NS()))),
             'autonomous_interfaces.msg':NS(SingleLaneState=NS),'sensor_msgs.msg':NS(Image=object,Range=lambda:NS(header=header(0))),
             'autonomous_localization.belief_grid':NS(BeliefGrid=NS(correct_lanes=like))}
        clock=lambda:self.t
        with patch.dict(sys.modules,ros),patch.object(live,'now',clock),patch.object(
             live.hw,'now',clock),patch.object(live.time,'time',clock),patch.object(
             live.time,'sleep',self.sleep),contextlib.redirect_stdout(io.StringIO()) as out:
            self.out=out
            n=live.Nodes()
            prompts={'side_effect':reply} if callable(reply) else {'return_value':reply}
            with patch('builtins.input',**prompts),patch.object(
                    live,'motors',return_value=self.motor_context()) as motor:
                live.session(n,self,args,self)
                return motor.call_count


if __name__=='__main__':
    s=Sim()
    try:s.run('full',*(sys.argv[1:] or ['32']))
    finally:print(s.out.getvalue())

"""Run the LIVE2 controller with synthetic images, encoders, IMU and ROS."""
import contextlib
import io
import math
import struct
import sys
import unittest
from collections import deque, Counter
from types import SimpleNamespace as NS
from inspect import signature
from unittest.mock import patch
import numpy as np
import live
from center import Center, detect, detail, fit, primary_rows
from preview import overlay,filtered


def limited(msg,bands):
    src=np.frombuffer(msg.data,np.uint8).reshape(480,640)
    out=np.full_like(src,175)
    for y in bands:
        k=y*480//100
        out[k:k+5]=src[k:k+5]
    msg.data=out.tobytes()
    return msg


def image(y=0.,yaw=0.,cm=40.,first=72.,last=90.,focal=512,scene='',bias=0.,pitch=0.):
    im=np.full((480,640),175,np.uint8)
    i=np.arange(int(4.8*first),int(4.8*last)+5)
    scale=420+10.2*((i-2)/4.8-82-pitch)
    mid=319.5+bias+scale*y/.4+focal*math.tan(yaw)
    for s in (-1,1):
        if scene=='single' and s==1:continue
        x=np.rint(mid+s*.5*scale*cm/40).astype(int)
        im[i[:,None],(x[:,None]+np.arange(-8,9)).clip(0,639)]=34
    if scene=='blank':im[:]=174
    if scene=='seam':im[:,85:89]=38
    if scene=='faint':im[im==34]=115
    if scene=='triple':im[:,311:328]=34
    if scene=='weak':im[im==34]=131
    if scene=='joint':im[:,300:307]=58
    if scene=='shine':
        im[im==34]=128
        im[:,223:230]=44
        im[:,305:355]=232
    if scene=='wall':
        im[:]=175
        im[:,190:440]=88
    if scene=='weak_single':
        im[im==34]=126
        im[:,322:]=177
    if scene=='weak_three':
        im[im==34]=131
        im[:,310:328]=131
    if scene=='gaps':
        for k in (75,81,87):im[int(k*4.8):int(k*4.8)+6]=172
    msg=NS(width=640,height=480,step=640,encoding='mono8',data=im.tobytes())
    if scene=='eight':return limited(msg,(72,74,76,78,82,84,88,90))
    if scene=='five':return limited(msg,(74,78,82,86,90))
    return msg


def like(grid,l,r,sigma_px):
    # Same likelihood form as the SPAN offline harness.
    a=(grid.lane_left_prediction-l)/sigma_px
    b=(grid.lane_right_prediction-r)/sigma_px
    grid.belief*=.95*np.exp(-(a*a-a*b+b*b)/1.5)/(2*math.pi*sigma_px**2*math.sqrt(.75))+.1/640**2
    grid.belief/=grid.belief.sum()


def header(t):
    return NS(stamp=NS(sec=int(t),nanosec=round((t-int(t))*1e9)))


class Sim:
    def __init__(self,y=0.,deg=0.,bias=0.,fault='',first=72.,focal=512,axis=0.,drift=0.,pitch=0.):
        self.y,self.h,self.bias,self.fault=y,math.radians(deg),bias,fault
        self.first,self.focal,self.axis,self.drift,self.pitch=first,focal,axis,drift,pitch
        self.x=self.l=self.r=self.vl=self.vr=self.z=0.
        self.t=self.next=100.
        self.start=None
        self.topics={}
        self.pending=deque()
        self.commands=[]
        self.poses=[]
        self.history=[]
        self.pose_queue=deque(maxlen=120)
        self.injected=Counter()

    @property
    def moving(self):
        return self.start is not None

    def sleep(self,dt):
        self.t+=dt
        if not self.moving:return
        _,l,r=self.commands[-1]
        k=1-math.exp(-dt/.08)
        self.vl+=k*(l*.0077*(1+self.bias)-self.vl)
        self.vr+=k*(r*.0077-self.vr)
        self.z=(self.vr-self.vl)/.18
        self.h+=self.z*dt
        self.l+=self.vl*dt
        self.r+=self.vr*dt
        self.x+=.5*(self.vl+self.vr)*dt*math.cos(self.h)
        self.y+=.5*(self.vl+self.vr)*dt*math.sin(self.h)
        self.pose_queue.append((self.t,self.y,self.h))

    def spin_once(self,timeout_sec):
        if not self.pending:self.sleep(timeout_sec)
        if self.t>=self.next:
            self.next=self.t+.064
            issue=self.fault if self.x>.18 else ''
            if self.fault=='intermittent':
                issue=''
                for start,kind in ((2.39,'eight'),(2.60,'shine'),(2.82,'weak'),(3.10,'joint'),(3.36,'five')):
                    if start<=self.x<start+.13:
                        issue=kind
                        self.injected[issue]+=1
            if issue!='lost':
                delay=.30 if issue=='stale' else .035
                y,h=self.y,self.h
                for t,u,v in reversed(self.pose_queue):
                    if t<=self.t-delay:
                        y,h=u,v
                        break
                m=image(y,h,40+2*math.sin(1.74*self.x),self.first,
                    focal=self.focal,scene=issue,bias=self.axis+.65*math.sin(7*self.t),pitch=self.pitch)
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
            if key in self.topics:
                if not (self.moving and self.fault=='markov' and key=='/track/lane0'):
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
            if self.fault=='gyro' and self.x>.18:raise OSError(121,'IMU')
            return struct.pack('>h',round(131*(math.degrees(self.z)-1+(self.drift if self.moving else 0))))
        if self.fault=='stall':return bytes(16)
        return struct.pack('<4i',round(self.l*7031),0,round(-7071*self.r),0)

    def send(self,cmd):
        if not self.moving:self.start=self.t
        if self.commands and cmd[0]-self.commands[-1][0]<.019:
            raise AssertionError('control clock did not advance')
        self.commands.append(cmd)
        self.history.append((self.x,self.y,self.h))

    def run(self,distance=1,speed=30,check=False,confirm=None,finish=False):
        args=live.options(['finish',str(distance),str(speed)] if finish else ['check'] if check else ['fused',str(distance),str(speed)])
        ros={'rclpy':NS(create_node=lambda name:self,ok=lambda:True),
             'rclpy.executors':NS(SingleThreadedExecutor=lambda:self),
             'rclpy.qos':NS(QoSProfile=NS,ReliabilityPolicy=NS(BEST_EFFORT=0)),
             'geometry_msgs.msg':NS(Vector3Stamped=lambda:NS(header=NS(),vector=NS()),
                PoseStamped=lambda:NS(header=NS(),pose=NS(position=NS(),orientation=NS()))),
             'autonomous_interfaces.msg':NS(SingleLaneState=NS),'sensor_msgs.msg':NS(Image=object),
             'autonomous_localization.belief_grid':NS(BeliefGrid=NS(correct_lanes=like))}
        clock=lambda:self.t
        with patch.dict(sys.modules,ros),patch.object(live,'now',clock),patch.object(
             live.hw,'now',clock),patch.object(live.time,'time',clock),patch.object(
             live.time,'sleep',self.sleep),contextlib.redirect_stdout(io.StringIO()) as out:
            self.out=out
            n=live.Nodes()
            if check:
                with patch.object(live,'motors') as motor:
                    live.session(n,self,args)
                    motor.assert_not_called()
                return
            if confirm is not None:
                with patch('builtins.input',side_effect=confirm),patch.object(
                        live,'motors',return_value=self.motor_context()) as motor:
                    live.session(n,self,args)
                    return motor.call_count
            return live.drive(n,self,self,args)

    def motor_context(self):
        return contextlib.nullcontext(self)


class LiveTests(unittest.TestCase):
    def test_distributed_pairs(self):
        for bands,ok in [((72,74,76,78,82,84,88,90),True),
                         ((72,76,80,84,88,90),True),
                         ((74,78,82,86,90),True),
                         ((74,78,86,90),False),
                         ((74,76,78,80,82),False),
                         ((72,76,80,84,90),False),
                         (range(76,84),False),
                         ((72,73,74,75,87,88,89,90),False)]:
            info={}
            msg=limited(image(-.002,.024),bands)
            p=detect(msg,info)
            print('Bands',list(bands),detail(info))
            self.assertEqual(p is not None,ok)
            if ok:
                self.assertTrue(p.sparse)
                self.assertEqual(len(p.points),len(bands))
                self.assertAlmostEqual(p.lateral(p.angle),-.002,delta=.002)
                state=Center(.024,-.002,26.5,50)
                state.mode='TRACK'
                state.base=50
                state.observe(p,.03)
                self.assertLessEqual(sum(state.command(.02,1.,0.)),60 if len(bands)==5 else 76)
                with self.assertRaises(SystemExit):
                    Center(-.09,0.,26.5,50).observe(p,.03)

    def test_local_contrast(self):
        for scene in ('weak','joint','shine'):
            for cm in (38,40,42):
                m=image(-.002,.024,cm,scene=scene)
                self.assertIsNone(fit(primary_rows(m))[0])
                info={}
                p=detect(m,info)
                self.assertEqual(info['source'],'local',detail(info))
                self.assertAlmostEqual(p.lateral(p.angle),-.002,delta=.002)
                self.assertAlmostEqual(p.angle,.024,delta=.005)
        for scene in ('wall','weak_three','weak_single','single','blank','triple'):
            self.assertIsNone(detect(image(scene=scene)),scene)
        m=image(scene='weak')
        src=np.frombuffer(m.data,np.uint8).reshape(480,640)
        for encoding in ('rgb8','bgr8','rgba8','bgra8'):
            channels=4 if 'a' in encoding else 3
            rgb=src[:,:,None]+np.random.default_rng(39).normal(0,17,(480,640,channels))
            if channels==4:rgb[:,:,3]=255
            m.encoding=encoding
            m.step=640*channels+8
            m.data=np.pad(np.clip(rgb,0,255).astype(np.uint8).reshape(480,-1),
                          ((0,0),(0,8))).tobytes()
            info={}
            p=detect(m,info)
            self.assertIsNotNone(p,detail(info))
            self.assertAlmostEqual(p.lateral(p.angle),0.,delta=.003)
            pixel=np.clip(rgb[-1,-1,:3],0,255).astype('uint8')
            if encoding.startswith('bgr'):pixel=pixel[::-1]
            self.assertTrue(overlay(m,p,info).endswith(pixel.tobytes()))

    def test_filter_view_matches_controller(self):
        for scene in ('','shine','weak','joint','five','eight','single','blank'):
            m=image(scene=scene)
            original=m.data
            actual,view,masks={},{},{}
            p=detect(m,actual)
            self.assertEqual(p,detect(m,view,masks))
            self.assertEqual(actual,view)
            self.assertEqual(m.data,original)
            for name in ('local','primary'):
                header,body=filtered(masks[name]).split(b'255\n',1)
                self.assertEqual(len(body),640*195)
                self.assertTrue(set(body)<={0,255})
                if scene=='blank':self.assertFalse(any(body))
                if scene=='weak':
                    self.assertEqual(bool(any(body)),name=='local')
                if scene=='five':
                    line_counts=np.any(np.frombuffer(body,np.uint8).reshape(39,5,640),axis=(1,2))
                    self.assertEqual(np.count_nonzero(line_counts),5)

    def test_noisy_floor(self):
        rng=np.random.default_rng(7)
        for scene in ('normal','dim','five','blank','single','triple','seam'):
            counts=Counter()
            for _ in range(40):
                m=image(.006,.02,scene=scene if scene!='seam' else '')
                pixels=np.frombuffer(m.data,np.uint8).reshape(480,640).copy()
                if scene=='dim':pixels[pixels==34]=119
                if scene=='seam':pixels[:,224:231]=39
                if scene=='triple':
                    pixels[:,311:328]=175
                    pixels[:,243:260]=34
                m.data=np.clip(pixels+rng.normal(0,21,pixels.shape),0,255).astype(np.uint8).tobytes()
                info={}
                p=detect(m,info)
                counts[info['source']]+=1
                if scene in ('blank','single','triple'):
                    self.assertIsNone(p,scene)
                else:
                    self.assertIsNotNone(p,scene)
                    self.assertAlmostEqual(p.lateral(p.angle),.006,delta=.01)
                    self.assertAlmostEqual(p.angle,.02,delta=.02)
            print('Synthetic noise',scene,dict(counts))

    def test_intermittent(self):
        s=Sim(.015,-1,.01,'intermittent')
        s.run(4,50,confirm=lambda prompt:'GO')
        self.assertIn('FINISH estimated',s.out.getvalue())
        self.assertEqual(set(s.injected),{'eight','shine','weak','joint','five'})
        self.assertTrue(any(l+r<=60 for (x,y,h),(_,l,r) in zip(s.history,s.commands)
                            if 3.39<x<3.48))
        self.assertLess(abs(s.x-4),.025)
        self.assertLess(max(abs(y) for x,y,h in s.history if x>2),.012)
        self.assertTrue(any(l+r<=76 for (x,y,h),(_,l,r) in zip(s.history,s.commands)
                            if 2.42<x<2.55))
        print('4m disturbances',dict(s.injected),s.out.getvalue().splitlines()[-2])

    def test_rejection_frame(self):
        s=Sim(fault='single')
        with self.assertRaises(live.PairLoss) as e:s.run()
        msg,info=e.exception.msg,e.exception.info
        self.assertEqual(info['source'],'rejected')
        self.assertIn('primary=',str(e.exception))
        self.assertIn('local=',str(e.exception))
        self.assertIsNone(detect(msg))
        self.assertEqual(len(overlay(msg,None,info).split(b'255\n',1)[1]),640*480*3)

    def test_pose(self):
        for y,deg in ((.035,0),(-.035,0),(0,4.1),(0,-4.1)):
            for first in (70,72,74):
                for cm in (38,40,42):
                    p=detect(image(y,math.radians(deg),cm,first))
                    self.assertAlmostEqual(p.lateral(p.angle),y,delta=.003)
                    self.assertAlmostEqual(math.degrees(p.angle),deg,delta=.3)
        for scene in ('single','blank','triple'):self.assertIsNone(detect(image(scene=scene)))
        self.assertIsNone(detect(image(first=82)))

    def test_weak_contrast_and_rgb(self):
        rng=np.random.default_rng(17)
        for scene in ('seam','faint','gaps'):
            m=image(.028,math.radians(-2.5),scene=scene,first=74.)
            gray=np.frombuffer(m.data,np.uint8).reshape(480,640)
            rgb=np.clip(gray[:,:,None]+rng.normal(0,5,(480,640,3)),0,255).astype(np.uint8)
            m.data=np.pad(rgb.reshape(480,1920),((0,0),(0,8))).tobytes()
            m.step=1928
            m.encoding='rgb8'
            p=detect(m)
            self.assertAlmostEqual(p.lateral(p.angle),.028,delta=.004)
            self.assertAlmostEqual(math.degrees(p.angle),-2.5,delta=.35)

    def test_outward_guard_and_gyro(self):
        for side in (-1,1):
            with self.assertRaises(SystemExit):
                Center(math.radians(side*5),side*.036,26.5,50)
            c=Center(0.,0.,26.5,50)
            c.predict(.02,0,0,side*35)
            l,r=c.command(.02,1.,None)
            self.assertGreater((l-r)*side,0)
        c=Center(0.,0.,26.5,50)
        with self.assertRaises(SystemExit):c.predict(.02,0,0,140)

    def test_no_motion(self):
        for y in (-.035,.035):
            s=Sim(y)
            s.run(check=True)
            self.assertIn('VISION | frames=45 primary=45',s.out.getvalue())
            self.assertIn('STATIC CHECK PASSED',s.out.getvalue())
            self.assertIn('RIGHT' if y>0 else 'LEFT',s.out.getvalue())
            self.assertFalse(s.commands)
        for y,deg in ((.06,0),(-.06,0),(0,14)):
            s=Sim(y,deg)
            with self.assertRaises(SystemExit):s.run()
            self.assertFalse(s.commands)

    def test_confirm_and_remeasure(self):
        for speed,reply in ((30,''),(70,'GO')):
            s=Sim()
            self.assertEqual(s.run(speed=speed,confirm=lambda prompt:reply),0)
            self.assertFalse(s.commands)
        s=Sim(-.03)
        def confirm(prompt):
            self.assertFalse(s.commands)
            self.assertIn('LEFT',s.out.getvalue())
            s.y=.03
            s.sleep(2.)
            return 'GO'
        self.assertEqual(s.run(confirm=confirm),1)
        self.assertGreater(s.commands[0][1],s.commands[0][2])
        self.assertIn('FINISH estimated',s.out.getvalue())

    def test_stops(self):
        for fault in ('lost','stale','single','blank','gyro','stall','markov'):
            with self.subTest(fault=fault):
                s=Sim(fault=fault)
                with self.assertRaises(SystemExit) as err:s.run()
                self.assertTrue(s.commands)
                self.assertLess(s.x,.25)
                print(fault,str(err.exception),round(s.x,3))

    def test_short(self):
        for y,deg in ((.035,0),(-.035,0),(0,4.1),(0,-4.1)):
            s=Sim(y,deg,first=74)
            x,_=s.run()
            self.assertLess(abs(x-1),.02)
            self.assertLess(abs(s.y),.013)
            self.assertTrue(s.poses)
            self.assertTrue((s.commands[0][1]-s.commands[0][2])*(y+deg)>0)
            print('1m start cm',round(y*100,2),'heading',deg,'end cm',round(100*s.y,3))

    def test_long(self):
        for pwm in (50,70):
            for y,deg,bias,focal,drift,pitch in (
                    (.035,0,.02,512,.28,0),(-.035,0,-.02,512,-.28,0),
                    (.015,-3,-.03,455,.4,-4),(-.015,3,.03,565,-.4,4)):
                s=Sim(y,deg,bias,'gaps',first=74,focal=focal,drift=drift,pitch=pitch)
                x,elapsed=s.run(10,pwm)
                peak=max(abs(z) for d,z,_ in s.history if d>1.5)
                self.assertLess(abs(s.x-10),.025)
                self.assertLess(peak,.018)
                self.assertTrue(all(23<=min(l,r)<=max(l,r)<=70 for _,l,r in s.commands))
                self.assertTrue(any(l+r>=2*pwm-4 for _,l,r in s.commands))
                print('10m',pwm,'start cm',round(y*100,2),'angle',deg,
                      'end',round(s.x,3),'peak after 1.5m cm',round(peak*100,3))


if __name__=='__main__':unittest.main()

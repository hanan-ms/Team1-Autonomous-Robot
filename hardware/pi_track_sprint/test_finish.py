"""Synthetic straight runs. No ROS services, GPIO or motor access."""
import math
import io
import sys
import unittest
from contextlib import contextmanager, redirect_stderr, redirect_stdout
from unittest.mock import Mock, patch

import live
from center import Center, detect, detail
from end_tape import EndTape, MAX_TIME
from test_live import Sim, image


class Route(Sim):
    def __init__(self,tape=10.2,fault_at=None,late='',**kwargs):
        super().__init__(**kwargs)
        self.tape,self.fault_at,self.late=tape,fault_at,late
        self.cut=None

    def scene(self,y,h,cm,first,**kwargs):
        # An example camera 11 cm ahead of the encoder origin, 40 cm
        # nominal stripe spacing. These are simulation inputs only.
        d=self.tape-self.x-.11
        far=math.ceil(82+(204.8/d-420)/10.2) if d>0 else 95
        m=image(y,h,cm,max(first,far)+self.pitch,**kwargs)
        if self.fault=='black':
            m.data=bytes(len(m.data))
        return m

    def spin_once(self,timeout_sec):
        if self.fault_at is not None and self.x>=self.fault_at:
            self.fault=self.late
        super().spin_once(timeout_sec)

    @contextmanager
    def motor_context(self):
        try:
            yield self
        finally:
            self.cut=self.x

    def sleep(self,dt):
        if self.cut is None:
            return super().sleep(dt)
        self.t+=dt
        decay=math.exp(-dt/.08)
        self.l+=self.vl*.08*(1-decay)
        self.r+=self.vr*.08*(1-decay)
        self.x+=(self.vl+self.vr)*.04*(1-decay)*math.cos(self.h)
        self.vl*=decay
        self.vr*=decay

    def drive(self,finish=True,reply=None,pwm=70,distance=10):
        if reply is None:reply='GO'+str(pwm) if finish else 'GO'
        with patch('test_live.image',self.scene):
            return self.run(distance,pwm if finish else 50,finish=finish,confirm=lambda prompt:reply)


def recent():
    end=EndTape()
    c=Center(0.,0.,26.5,70)
    c.x=c.travel=9.1
    c.mode='TRACK'
    for i,first in enumerate((72,72,73,75,78)):
        end.observe(i*.067,detect(image(first=first)),c,.53)
    return end,c


def loss(e,c,first=79,t=.335):
    info={}
    m=image(first=first)
    assert detect(m,info) is None
    return e.accept_loss(t,c,c.travel,c.travel,info,m,.11)


def tail_image(yaw=0.,noise=0,**kwargs):
    # Short remaining strips and isolated dark marks on the floor.
    msg=image(first=82,yaw=yaw,**kwargs)
    pixels=bytearray(msg.data)
    for band in range(84,84+noise):
        for row in range(band*480//100,band*480//100+5):
            start=row*640+300
            pixels[start:start+7]=bytes([34])*7
    msg.data=bytes(pixels)
    return msg


class GapRoute(Route):
    """One late image then a synthetic noisy remnant, not Pi camera data."""
    delayed=False
    jitter=False
    injected_tail=False

    def spin_once(self,timeout_sec):
        if not self.delayed and self.x>9.51 and self.t>=self.next:
            self.next+=.045
            self.delayed=self.jitter=True
        super().spin_once(timeout_sec)

    def sleep(self,dt):
        if self.jitter and dt>.015:
            dt+=.0004
            self.jitter=False
        super().sleep(dt)

    def scene(self,y,h,cm,first,**kw):
        if not self.injected_tail and self.x>9.60:
            self.injected_tail=True
            return tail_image(y=y,yaw=h,cm=cm,noise=1,**kw)
        return super().scene(y,h,cm,first,**kw)


class FinishTests(unittest.TestCase):
    def test_tail_yaw_and_false_shifts(self):
        e,c=recent()
        self.assertTrue(loss(e,c))
        original=e.start
        msg=tail_image(yaw=-.03)
        info={}
        self.assertIsNone(detect(msg,info))
        self.assertEqual(detail(info),'primary=span=8% local=span=8%')
        self.assertFalse(e.consistent(info['rows']))
        # A visual shift unsupported by body motion still stops.
        self.assertFalse(e.accept_loss(.4,c,9.14,9.14,info,msg,.22))
        self.assertIn('tail conflict',e.blocker)
        c.angle=-.03
        self.assertTrue(e.accept_loss(.4,c,9.14,9.14,info,msg,.22))
        self.assertEqual(e.start,original)
        self.assertEqual((c.angle,c.y,e.corrected),(-.03,0.,1))
        info['secondary']=[]
        self.assertFalse(e.accept_loss(.4,c,9.14,9.14,info,msg,.22))

    def test_tail_noise_requires_independent_support(self):
        for n in (1,2,3):
            e,c=recent()
            self.assertTrue(loss(e,c))
            msg=tail_image(noise=n)
            info={}
            self.assertIsNone(detect(msg,info))
            self.assertFalse(e.consistent(info['rows']))
            self.assertEqual(e.accept_loss(.4,c,9.14,9.14,info,msg,.22),n<=2)
            info['secondary']=info['rows']
            self.assertFalse(e.accept_loss(.4,c,9.14,9.14,info,msg,.22))
            self.assertIn('tail conflict',e.blocker)
            self.assertFalse(e.accept_loss(.4,c,9.14,9.14,{'local':'ambiguous=1'},msg,.22))
            self.assertIn('ambiguous',e.blocker)

    def test_gap_cap_only_during_stable_final_approach(self):
        e,c=recent()
        c.base=c.limit=85
        c.x=9.548
        self.assertAlmostEqual(e.gap_limit(c,.1004,83),81.94)
        self.assertAlmostEqual(e.gap_limit(c,.11,83),56.5)
        self.assertEqual(e.gap_limit(c,.120,83),30)
        for field,value in [('mode','CENTER'),('sparse',True),('angle',.05),
                            ('x',8.99),('rate',15),('y',.018)]:
            with patch.object(c,field,value):
                self.assertEqual(e.gap_limit(c,.1004,83),30)
        e.history.popleft()
        self.assertEqual(e.gap_limit(c,.1004,83),30)

    def test_gap_and_short_tail_at_85(self):
        s=GapRoute()
        s.drive(pwm=85)
        out=s.out.getvalue()
        self.assertTrue(s.delayed and s.injected_tail)
        self.assertIn('reason=camera-gap gap=100.4ms',out)
        self.assertIn('TAIL | motion checks passed=1',out)
        self.assertIn('END TAPE |',out)
        self.assertAlmostEqual(s.cut,10,delta=.022)
        self.assertGreater(min((l+r)/2 for (x,_,_),(_,l,r)
                           in zip(s.history,s.commands) if x>9.5),75)
        print('simulated gap at PWM 85',*[line for line in out.splitlines()
              if line.startswith(('SLOW','END TAPE','TAIL | motion','FINISH estimated'))])

    def test_gap_that_persists_at_85_still_stops(self):
        s=Route(10.2,9.51,'lost')
        with self.assertRaisesRegex(SystemExit,'camera timeout'):
            s.drive(pwm=85)
        self.assertNotIn('END TAPE |',s.out.getvalue())
        self.assertLess(s.cut,9.65)
        self.assertEqual(sum(s.commands[-1][1:]),60)

    def test_speed_steps(self):
        for pwm in live.hw.SPEED_STEPS:
            for bias in (.01,-.02):
                with self.subTest(pwm=pwm,bias=bias):
                    s=Route(bias=bias,drift=.25)
                    s.drive(pwm=pwm)
                    self.assertAlmostEqual(s.cut,10,delta=.022)
                    self.assertLess(abs(s.y),.02)
                    self.assertTrue(all(23<=min(l,r)<=max(l,r)<=pwm for _,l,r in s.commands))
                    self.assertEqual(max(s.commands[-1][1:]),pwm)
                    out=s.out.getvalue()
                    self.assertIn('END TAPE |',out)
                    self.assertIn('ROLL estimated',out)
                    print('PWM',pwm,'bias',bias,*[line for line in out.splitlines()
                          if line.startswith(('Peak speed','FINISH estimated'))])

    def test_stage_and_confirmation(self):
        for args in (['finish','10','105'],['finish','10','71'],['finish','100'],
                     ['finish','1','100'],['fused','10','100']):
            with redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                live.options(args)
        for wrong in ('GO','GO70','GO95',''):
            s=Route()
            self.assertEqual(s.drive(reply=wrong,pwm=100),0)
            self.assertFalse(s.commands)
        s=Route()
        s.drive(pwm=75,distance=4)
        self.assertAlmostEqual(s.cut,4,delta=.022)
        self.assertNotIn('END TAPE |',s.out.getvalue())
        s=Route(fault_at=3.6,late='blank')
        with self.assertRaises(live.PairLoss):
            s.drive(pwm=75,distance=4)
        self.assertLess(s.cut,3.75)

    def test_guard_messages_and_frozen_limit(self):
        e,c=recent()
        self.assertTrue(loss(e,c))
        self.assertAlmostEqual(e.end_limit,.59)
        e.guard(.40,c,9.11,9.10,.57)
        for v,dl,reason in [(.598,0.,'speed outside range'),(.53,.03,'wheel mismatch'),
                            (.15,.03,'speed outside range + wheel mismatch')]:
            with self.assertRaises(SystemExit) as err:
                e.guard(.46,c,9.1+dl,9.1,v)
            self.assertIn(reason,str(err.exception))
            self.assertIn('X=9.100m',str(err.exception))
            self.assertIn('wheel delta=',str(err.exception))
            self.assertIn('v=%.4f'%v,str(err.exception))
        self.assertAlmostEqual(e.end_limit,.59)
        high=EndTape(100)
        self.assertEqual(high.ceiling,.84)
        with self.assertRaisesRegex(SystemExit,'track overspeed'):
            high.speed_check(c,.85)
        for t,p,a,y in e.history:
            high.observe(t,p,c,.70)
        self.assertTrue(loss(high,c))
        self.assertAlmostEqual(high.end_limit,.76)
        with self.assertRaisesRegex(SystemExit,'speed outside range'):
            high.guard(.40,c,9.1,9.1,.77)

    def test_motor_worker(self):
        # Actual worker code, entirely fake clock, bus and pipe.
        for pwm in (68,70,75,100):
            bus,pipe=Mock(),Mock()
            pipe.recv.side_effect=[(20.,pwm,pwm-2),(20.,pwm+1,pwm)]
            with patch.dict(sys.modules,{'smbus':Mock(SMBus=lambda _:bus)}), \
                 patch.object(live.hw,'signal',Mock()),patch.object(live.hw.time,'sleep'), \
                 patch.object(live.hw,'now',return_value=20.),redirect_stdout(io.StringIO()), \
                 self.assertRaisesRegex(RuntimeError,'invalid or stale'):
                live.hw.motor(pipe,50,pwm)
            commands=[call.args[2] for call in bus.write_i2c_block_data.call_args_list]
            self.assertEqual(commands[-2:],[ [pwm,0,(-(pwm-2))&255,0], [0,0,0,0] ])
            bus.close.assert_called_once()
        with self.assertRaisesRegex(SystemExit,'invalid motor ceiling'):
            live.hw.motor(None,50,101)

    def test_faults_at_100(self):
        for fault in ('black','lost','stale','gyro','stall'):
            with self.subTest(fault=fault):
                s=Route(10.2,9.70,fault)
                with self.assertRaises(SystemExit) as err:s.drive(pwm=100)
                self.assertIn('END TAPE |',s.out.getvalue())
                self.assertLess(s.cut,9.93)
                print('100',fault,round(s.cut,3),err.exception)

    def test_span_and_guards(self):
        e,c=recent()
        c.x=8.999
        self.assertFalse(loss(e,c))
        c.x=9.
        self.assertTrue(loss(e,c))
        origin=e.start
        self.assertTrue(loss(e,c,95,.405))
        self.assertEqual(e.start,origin)
        e.guard(.41,c,9.1,9.1,.39)
        for t,l,r,v in ((.34+MAX_TIME,9.1,9.1,.38),(.4,9.14,9.1,.38),(.4,9.1,9.1,.06)):
            with self.assertRaises(SystemExit):e.guard(t,c,l,r,v)
        c.angle=.04
        with self.assertRaisesRegex(SystemExit,'projected'):e.guard(.5,c,9.1,9.1,.39)
        c.angle=.08
        with self.assertRaisesRegex(SystemExit,'heading'):e.guard(.5,c,9.1,9.1,.39)

    def test_recent_only(self):
        e,c=recent()
        self.assertFalse(loss(e,c,t=.55))
        self.assertTrue(loss(e,c,95))
        e,c=recent()
        e.history.popleft()
        self.assertFalse(loss(e,c))
        e,c=recent()
        c.y=.02
        self.assertFalse(loss(e,c))
        e,c=recent()
        c.angle=.035
        self.assertFalse(loss(e,c))

    def test_conflicting_boundaries(self):
        e,c=recent()
        self.assertTrue(loss(e,c))
        short=image(first=81)
        info={}
        self.assertIsNone(detect(short,info))
        info['rows']=[(y,l+35,r) for y,l,r in info['rows']]
        self.assertFalse(e.accept_loss(.4,c,9.1,9.1,info,short,.2))
        info['rows']=[(y,300.,r+22) for y,l,r in info['rows']]
        self.assertFalse(e.accept_loss(.4,c,9.1,9.1,info,short,.2))
        self.assertFalse(e.accept_loss(.4,c,9.1,9.1,{'reason':'scans_disagree'},short,.2))
        with self.assertRaisesRegex(SystemExit,'conflicts'):
            e.observe(.41,detect(image(yaw=.1)),c,.53)

    def test_confirm(self):
        args=live.options(['finish'])
        self.assertEqual((args.metres,args.pwm),(10,70))
        for reply in ('','GO','GO60'):
            s=Route()
            self.assertEqual(s.drive(reply=reply),0)
            self.assertFalse(s.commands)
            self.assertIsNone(s.cut)

    def test_ceiling_and_steering(self):
        e,c=recent()
        c.base=70
        self.assertEqual(c.command(.02,.002,None,taper=False),(70,70))
        for direction in (1,-1):
            c.angle=direction*.03
            l,r=c.command(.02,.002,None,taper=False)
            self.assertEqual(max(l,r),70)
            self.assertGreater(direction*(l-r),0)
        self.assertIsNone(c.command(.02,0.,None,taper=False))
        e,c=recent()
        self.assertTrue(loss(e,c))
        e.guard(.4,c,9.1,9.1,.56)
        with self.assertRaisesRegex(SystemExit,'speed'):
            e.guard(.4,c,9.1,9.1,.60)

    def test_no_end_ramp(self):
        for tape in (10.2,9.75,12.):
            with self.subTest(tape=tape):
                s=Route(tape,bias=.01,drift=.15)
                self.assertEqual(s.drive(),1)
                out=s.out.getvalue()
                self.assertEqual(out.count('END TAPE |'),int(tape<11))
                self.assertIn('ROLL estimated',out)
                self.assertLess(abs(s.cut-10),.022)
                self.assertLess(abs(s.y),.02)
                self.assertGreater(s.x,s.cut+.015)
                tail=[(l,r) for (x,_,_),(_,l,r) in zip(s.history,s.commands) if x>=9.]
                self.assertTrue(tail)
                self.assertTrue(all(max(l,r)==70 for l,r in tail))
                self.assertTrue(all(23<=min(l,r)<=max(l,r)<=70 for _,l,r in s.commands))
                print('Final metre commands',len(tail),'peak wheel always 70, last',tail[-1])
                print('simulated tape',tape,'cut',round(s.cut,3),'settled',round(s.x,3))
                print(*[k for k in out.splitlines() if k.startswith(('END TAPE','FINISH estimated','ROLL '))],sep='\n')

    def test_ordinary_fused_still_stops(self):
        s=Route()
        with self.assertRaises(live.PairLoss) as err:s.drive(finish=False)
        self.assertTrue(9.45<s.cut<9.7)
        self.assertLess(sum(s.commands[-1][1:]),100)
        print('standard fused',round(s.cut,3),err.exception)

    def test_end_contrast(self):
        for scene in ('joint','gaps','shine','weak'):
            with self.subTest(scene=scene):
                s=Route(10.2,9.37,scene,bias=.025,drift=.28)
                s.drive()
                self.assertIn('END TAPE |',s.out.getvalue())
                self.assertAlmostEqual(s.cut,10,delta=.022)

    def test_vertical_framing(self):
        # Shift the markings up without claiming measured camera angles.
        for shift in (0,-3,-6,-9):
            with self.subTest(shift=shift):
                old=Route(pitch=shift)
                with self.assertRaises(live.PairLoss):old.drive(finish=False)
                new=Route(pitch=shift)
                new.drive()
                self.assertAlmostEqual(new.cut,10,delta=.022)
                print('simulated vertical shift %d%% | fused %.3f | finish %.3f' %
                      (shift,old.cut,new.cut))

    def test_early_end_or_unexpected_loss(self):
        for tape,late in ((9.45,''),(12.,'blank'),(12.,'single')):
            with self.subTest(tape=tape,late=late):
                s=Route(tape,9.55,late)
                with self.assertRaises(live.PairLoss):s.drive()
                self.assertNotIn('END TAPE |',s.out.getvalue())
                self.assertLess(s.cut,9.65)

    def test_loss_during_finish(self):
        for fault in ('black','lost','stale','gyro','stall'):
            with self.subTest(fault=fault):
                s=Route(10.2,9.73,fault)
                with self.assertRaises(SystemExit) as err:s.drive()
                self.assertIn('END TAPE |',s.out.getvalue())
                self.assertNotIn('FINISH estimated',s.out.getvalue())
                self.assertTrue(9.73<=s.cut<9.9)
                print('end fault',fault,round(s.cut,3),err.exception)


if __name__=='__main__':unittest.main()

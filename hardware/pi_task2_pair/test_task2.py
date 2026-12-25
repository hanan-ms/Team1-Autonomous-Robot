"""Synthetic closed-loop tests, no devices or ROS processes."""
import math
import unittest
from unittest.mock import patch
from contextlib import redirect_stdout
import io
import live
import sonar
from road import Ranges,PROFILES,Course,marks
from center import Center,detect
from simulation import Sim,margin
from end_tape import EndTape


class CourseTests(unittest.TestCase):
    def test_gpio_edges(self):
        for cm,expected in [(1,1),(205,205),(401,math.inf)]:
            edges=[sonar.EVENT.pack(t,k,24) for t,k in ((50000,1),(50000+58000*cm,2))]
            with patch.object(sonar,'write_trigger'),patch.object(sonar.time,'monotonic_ns',
                    side_effect=[0,1,16000,20000,30000]),patch.object(sonar.select,'select',
                    return_value=([1],[],[])),patch.object(sonar.os,'read',side_effect=edges):
                self.assertEqual(sonar.measure(2,1),expected)
        with patch.object(sonar,'write_trigger'),patch.object(sonar.select,'select',
                return_value=([],[],[])):
            self.assertIsNone(sonar.measure(2,1))

    def test_body(self):
        self.assertAlmostEqual(margin(4,.4,0,[(4,0)],.4),.0675)
        self.assertLess(margin(4,0,0,[(4,0)],.24),0)
        self.assertLess(margin(4,.4,.5,[(4,0)],.4),0)
        self.assertLess(margin(3.72,0,0,[(4,0)],.24),0)

    def test_slow_or_unverified_start(self):
        road=Course(10)
        c=Center(0.,0.,26.5,70)
        p=detect(Sim().frame(0.,0.,''))
        for i,d in enumerate([1.56,1.52,1.48]):
            c.x=3.7-d
            road.ping(i*.1,d,c)
        road.check(.22,c,p)
        self.assertIsNone(road.turn)
        c.mode='TRACK'
        road.check(.22,c,p)
        self.assertIsNone(road.turn)
        c.base=PROFILES[70]
        road.check(.22,c,None)
        self.assertIsNone(road.turn)
        road.check(.22,c,p)
        self.assertIsNotNone(road.turn)

    def test_two_obstacles(self):
        for pwm,kw in (
            (32,dict(width=.4,bias=.02,track=.20,noise=6)),
            (32,dict(width=.4,fault='weak',at=1.82)),
            (32,dict(width=.12,first=72,focal=635,bias=.025)),
            (50,dict(width=.4,bias=.02,drift=-.25)),
            (60,dict(width=.4,first=73,focal=636,angle=2)),
            (70,dict(width=.4,bias=-.02,drift=.25)),
            (70,dict(width=.24,track=.23,vscale=.0084,tape=10.)),
            (80,dict(width=.40)),
            (80,dict(width=.40,bias=.02,track=.20,noise=6)),
            (80,dict(width=.40,bias=-.02,drift=.25)),
            (80,dict(width=.12,first=72,focal=635,bias=.025)),
            (80,dict(y=.015,focal=635,tape=10.)),
            (32,dict(y=.015,focal=635,tape=10.))):
            with self.subTest(pwm=pwm,kw=kw):
                s=Sim(**kw)
                self.assertEqual(s.run('full',str(pwm)),1)
                out=s.out.getvalue()
                events=[v.split(' |')[0] for v in out.splitlines()
                        if v.startswith(('CHANGE ','LOCK ','END TAPE'))]
                self.assertEqual(events,['CHANGE LEFT','LOCK LEFT','CHANGE RIGHT','LOCK RIGHT','END TAPE'])
                self.assertIn('FINISH estimated',out)
                self.assertIn('ROLL estimated',out)
                self.assertGreater(s.published,100)
                self.assertTrue(s.poses and max(s.poses)>.36 and min(s.poses)<.03)
                self.assertLess(abs(s.cut-10),.035)
                self.assertGreater(s.clearance,0)
                self.assertTrue(all(23<=min(l,r)<=max(l,r)<=max(68,pwm) for _,l,r in s.commands))
                self.assertTrue(any(max(l,r)==pwm for _,l,r in s.commands[-8:]))
                for x0,target in ((2.4,PROFILES[pwm]),(4.5,pwm),(6.4,PROFILES[pwm]),(8.5,pwm)):
                    subset=[(l,r) for (_,l,r),(x,y,h) in zip(s.commands,s.history) if x0<x<x0+.35]
                    self.assertTrue(subset)
                    if x0 in (2.4,6.4):self.assertTrue(all(l+r==target*2 for l,r in subset))
                    else:self.assertTrue(all(max(l,r)>=target for l,r in subset))
                print('PWM',pwm,'turn',PROFILES[pwm],'obstacle',s.width,'cut',round(s.cut,3),
                      'clearance sample',round(s.clearance,3),'peak m/s',max(float(v.split(' v=')[1].split()[0]) for v in out.splitlines() if ' v=' in v))
                if pwm==80:
                    for event in out.splitlines():
                        if event.startswith('CHANGE '):
                            self.assertTrue(1.40<=float(event.split('sonar=')[1].split('m')[0])<=1.50)
                    print(*[v for v in out.splitlines() if v.startswith(('CHANGE ','LOCK ','END TAPE','FINISH ','ROLL '))],sep='\n')

    def test_first(self):
        s=Sim(width=.4)
        self.assertEqual(s.run('first'),1)
        self.assertIn('LOCK LEFT',s.out.getvalue())
        self.assertNotIn('CHANGE RIGHT',s.out.getvalue())
        self.assertAlmostEqual(s.cut,5,delta=.025)
        self.assertAlmostEqual(s.y,.4,delta=.025)
        self.assertGreater(s.clearance,0)

    def test_preflight(self):
        for args in (('check',),('first',),('full','70')):
            s=Sim()
            self.assertEqual(s.run(*args,reply='GO'),0)
            self.assertFalse(s.commands)
            self.assertEqual('CHECK DONE' in s.out.getvalue(),args[0]=='check')
        for issue in ('too_close','no_stream','black','stale'):
            s=Sim(at=0.,fault=issue)
            with self.assertRaises(SystemExit):s.run('full')
            self.assertFalse(s.commands)

    def test_echo_diagnostics(self):
        for events,expected in [([], (None,'no_rise')), ([(50000,1)],(None,'no_fall')),
            ([(50000,1),(51050000,2)],(math.inf,'long_pulse')),
            ([(50000,1),(71050000,2)],(None,'late_edge')),
            ([(50000,1),(70000,1)],(None,'extra_rise')),
            ([(50000,1),(108000,2)],(1.,'measured'))]:
            queue=[sonar.EVENT.pack(t,k,24) for t,k in events]
            with patch.object(sonar,'write_trigger'),patch.object(sonar.time,'monotonic_ns',
                    side_effect=[0,1,16000,20000,30000]),patch.object(sonar.select,'select',
                    side_effect=lambda *a:([1] if queue else [],[],[])),patch.object(
                    sonar.os,'read',side_effect=lambda *a:queue.pop(0)):
                self.assertEqual(sonar.read_pulse(2,1),expected)

    def test_trigger(self):
        r=Ranges()
        for t,d in [(1,2.13),(1.04,2.11),(1.08,2.08)]:
            r.ping(t,d,3.7-d,0,False)
        self.assertFalse(r.ready)
        with self.assertRaisesRegex(SystemExit,'timestamp'):r.ping(1.08,2.08,1.62,0,False)
        r.ping(1.16,None,1.6,0,False)
        self.assertFalse(r.ready)
        for t,d in [(1.25,1.56),(1.33,1.52),(1.41,1.48)]:
            r.ping(t,d,3.7-d,0,False)
        self.assertTrue(r.fresh(1.43))
        self.assertFalse(r.fresh(1.6))
        with self.assertRaisesRegex(SystemExit,'stale'):r.fresh(1.72)
        r=Ranges()
        for i in range(4):r.ping(i*.09,2.,1.6,0,False)
        self.assertFalse(r.ready)
        with self.assertRaisesRegex(SystemExit,'late'):r.ping(.36,1.39,2,0,False)

    def test_sonar_faults(self):
        for issue,at,reason in (('absent',.4,'not confirmed'),('early',.3,'unexpected'),
                                ('no_stream',.4,'stale'),('unplugged',.4,'pulse'),
                                ('too_close',2.2,'obstacle'),('too_close',9.72,'obstacle'),
                                ('absent',4.1,'not confirmed')):
            with self.subTest(issue=issue,at=at):
                s=Sim(fault=issue,at=at)
                with self.assertRaisesRegex(SystemExit,reason):s.run('full','70')
                self.assertNotIn('FINISH estimated',s.out.getvalue())
                self.assertLess(s.cut,9.95)
                if at<1:self.assertNotIn('CHANGE LEFT',s.out.getvalue())

    def test_vision_faults(self):
        for issue,at,reason in (('blank',.6,'reliable pair'),('blank',2.55,'divider'),
                               ('no_third',1.8,'target'),('stale',2.15,'stale camera'),
                               ('lost',2.15,'camera timeout'),('black',2.15,'reliable pair'),
                               ('black',2.55,'exposure'),
                               ('markov',.4,'Markov'),('gyro',2.55,'IMU'),
                               ('stall',2.15,'encoder'),('blank',9.12,'end unconfirmed'),
                               ('lost',9.72,'camera timeout')):
            with self.subTest(issue=issue):
                s=Sim(fault=issue,at=at)
                with self.assertRaisesRegex(SystemExit,reason):s.run('full','70')
                self.assertNotIn('FINISH estimated',s.out.getvalue())
                self.assertLess(s.cut,9.95)
                if issue=='no_third':self.assertLess(s.cut,3.7)

    def test_history(self):
        e=EndTape()
        c=Center(0,0,26.5,70)
        c.mode='TRACK'
        for i,k in enumerate((72,73,74,76,78)):
            c.x=c.travel=9.13+.042*i
            e.observe(.07*i,detect(Sim(first=k).frame(0,0,'')),c)
        m=Sim(first=79).frame(0,0,'')
        info={}
        self.assertIsNone(detect(m,info))
        self.assertTrue(e.accept_loss(.35,c,0.,0.,info,m,.08))
        e.guard(.37,c,.01,.01,.61)
        with self.assertRaisesRegex(SystemExit,'wheel difference'):e.guard(.39,c,.05,.01,.61)
        with self.assertRaisesRegex(SystemExit,'speed'):e.guard(.39,c,.02,.02,.92)
        with self.assertRaisesRegex(SystemExit,'time limit'):e.guard(.36+e.timeout,c,.02,.02,.61)
        self.assertFalse(EndTape().accept_loss(.35,c,0.,0.,info,m,.08))

    def test_stripe_identity(self):
        s=Sim()
        obj=detect(s.frame(0.,0.,''))
        ref={k:r-l for k,l,r in obj.points}
        for y,expect in ((0.,[True,True,False]),(.40,[False,True,True])):
            support=marks(s.frame(y,0.,''),ref,y,0.)
            self.assertEqual([p>=5 for p in support],expect)


if __name__=='__main__':unittest.main()

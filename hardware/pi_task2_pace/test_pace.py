"""Timing and controller checks for the PACE straight-line ramp."""
import math
import unittest
from unittest.mock import patch
from center import Center
from simulation import Sim
from road import Course
from types import SimpleNamespace


class PaceTests(unittest.TestCase):
    def ready(self):
        c=Center(0.,0.,26.5,80)
        c.mode='TRACK'
        c.locked=4
        return c

    def test_only_confirmed_straights(self):
        c=self.ready()
        self.assertEqual(c.ramp_rate(0.,80),48.)
        for cap in (None,30,32,48,70,79):
            self.assertEqual(c.ramp_rate(0.,cap),24.)
        for markov in (None,.014,-.02):
            self.assertEqual(c.ramp_rate(markov,80),24.)
        for prop,v in [('mode','CENTER'),('locked',3),('limit',70),('y',-.014),
                       ('angle',math.radians(2.1)),('rate',-6.1),('sparse',True)]:
            c=self.ready()
            setattr(c,prop,v)
            self.assertEqual(c.ramp_rate(c.y,80),24.)

    def test_hold_slow_and_ceiling(self):
        c=self.ready()
        c.base=60.
        c.command(.02,1.,0.,cap=80,hold=True)
        self.assertEqual(c.base,60.)
        c.command(.02,2.,0.,cap=80,slow=True)
        self.assertEqual(c.base,30.)
        for i in range(65):
            before=c.base
            l,r=c.command(.02,2.,0.,cap=80,taper=False)
            self.assertLessEqual(c.base-before,.961)
            self.assertLessEqual(max(l,r),80)
        self.assertEqual(c.base,80.)

    def test_lock_checks_axle(self):
        c=self.ready()
        c.x,c.y,c.angle=7.9,.010,math.radians(-1.8)
        road=Course(10)
        road.step,road.final_entry=2,7.7
        p=SimpleNamespace(angle=c.angle,sparse=False)
        road.final_frame(c,p,.035)
        self.assertEqual(road.cap(c),30)
        c.y=.005
        road.final_frame(c,p,.035)
        self.assertEqual(road.cap(c),80)

    def test_time_and_lane_changes(self):
        runs=[]
        for ramp in (24.,48.):
            s=Sim(width=.40)
            s.obstacles=[(x+.26,y) for x,y in s.obstacles]
            with patch('center.STRAIGHT_RAMP',ramp):
                self.assertEqual(s.run('full','80'),1)
            lines=s.out.getvalue().splitlines()
            events=[line.split(' |')[0] for line in lines if line.startswith(('CHANGE ','LOCK ','END TAPE'))]
            self.assertEqual(events,['CHANGE LEFT','LOCK LEFT','CHANGE RIGHT','LOCK RIGHT','END TAPE'])
            elapsed=float(next(line for line in lines if line.startswith('FINISH ')).split('elapsed=')[1][:-1])
            for label in ('PHASE seconds','REASON seconds'):
                row=next(line for line in lines if line.startswith(label))
                total=sum(float(x.split('=')[1]) for x in row.split('|')[1].split())
                self.assertAlmostEqual(total,elapsed,delta=.05)
            self.assertAlmostEqual(s.cut,10.,delta=.035)
            self.assertGreater(s.clearance,0.)
            self.assertLessEqual(max(max(l,r) for t,l,r in s.commands),80)
            print('Ramp %.0f elapsed %.2fs minimum simulated gap %.2fcm'%(ramp,elapsed,100*s.clearance))
            runs.append((elapsed,s.clearance))
        self.assertLess(runs[1][0],runs[0][0]-.75)
        self.assertGreaterEqual(runs[1][1],runs[0][1]-.001)

    def test_experimental_limits(self):
        from hardware import pwm_pair
        for limit in (85,90):
            c=self.ready()
            c.limit=limit
            self.assertEqual(c.ramp_rate(0.,limit),72.)
            self.assertEqual(c.ramp_rate(0.,limit-1),24.)
            for base in range(30,limit+1):
                for turn in (True,False):
                    for correction in (-20,0,20):
                        l,r=pwm_pair(correction,base,limit,turn=turn)
                        self.assertTrue(23<=min(l,r)<=max(l,r)<=limit)
        with self.assertRaises(SystemExit):pwm_pair(0,91,91)

    def test_experimental_both_boxes(self):
        from road import MID_BOOST
        for limit in (85,90):
            s=Sim(width=.40)
            s.obstacles=[(x+.26,y) for x,y in s.obstacles]
            self.assertEqual(s.run('full',str(limit)),1)
            lines=s.out.getvalue().splitlines()
            events=[line.split(' |')[0] for line in lines if line.startswith(('CHANGE ','LOCK ','END TAPE'))]
            self.assertEqual(events,['CHANGE LEFT','LOCK LEFT','CHANGE RIGHT','LOCK RIGHT','END TAPE'])
            for line in lines:
                if line.startswith('CHANGE '):
                    self.assertTrue(1.40<=float(line.split('sonar=')[1].split('m')[0])<=1.50)
                    self.assertTrue(line.endswith('PWM 48'))
                    x0=float(line.split('X=')[1].split()[0])
                    middle=[(l+r)/2 for (_,l,r),(x,y,h) in zip(s.commands,s.history) if .2<x-x0<.90]
                    self.assertEqual(max(middle),48+MID_BOOST[limit])
            self.assertEqual(max(max(l,r) for t,l,r in s.commands),limit)
            self.assertGreater(s.clearance,.020)
            self.assertAlmostEqual(s.cut,10.,delta=.035)
            finish=next(line for line in lines if line.startswith('FINISH '))
            print(limit,finish)
            self.assertLess(float(finish.split('elapsed=')[1][:-1]),21 if limit==85 else 20)

    def test_fast_loss_and_late_echo(self):
        s=Sim(fault='blank',at=2.65)
        with self.assertRaisesRegex(SystemExit,'lost divider'):s.run('full','90')
        self.assertNotIn('LOCK LEFT',s.out.getvalue())
        s=Sim(fault='absent',at=.35)
        with self.assertRaisesRegex(SystemExit,'not confirmed'):s.run('full','90')
        self.assertNotIn('CHANGE LEFT',s.out.getvalue())
        s=Sim(fault='blank',noise=6,at=9.04)
        self.assertEqual(s.run('full','90'),1)
        self.assertIn('line loss',s.out.getvalue())
        self.assertAlmostEqual(s.cut,10.,delta=.035)

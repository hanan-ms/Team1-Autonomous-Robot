"""Regression for the right-lane alignment timeout near the second box."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import road
from center import Center,detect
from simulation import Sim


class PairChecks(unittest.TestCase):
    def setUp(self):
        self.sim=Sim()
        pair=detect(self.sim.frame(.4,0.,''))
        ref={k:r-l for k,l,r in pair.points}
        self.turn=SimpleNamespace(name='RIGHT',step=1,reference=ref)
        self.c=Center(math.radians(3.3),-.003,26.5,80)
        self.c.x=7.658
        self.c.rate=.6
        self.align=road.Align(self.turn,0.,self.c)

    def frame(self,index,missing=False):
        # Same counts as the stop report, synthetic row locations.
        t=.065*index
        self.c.x=7.658+.23*t
        msg=self.sim.frame(self.c.y,self.c.angle,'')
        pair=detect(msg)
        outer=set(range(60,74)) if not missing else set()
        divider=set(range(60,92))
        support=[outer,divider,set()]
        def fragmented(*args,debug,**kwargs):
            used=[(k,l,1) for k,l,r in pair.points if k in divider]
            used.extend((k,r,0) for k,l,r in pair.points if k in outer)
            debug.update(used=used)
            return support
        self.assertFalse(road.target_rows(support,1,pair))
        with patch('road.marks',side_effect=fragmented):
            return self.align.frame(t,self.c,msg,pair,.035)

    def test_keep_centering_until_straight(self):
        for i in range(1,14):
            self.assertFalse(self.frame(i))
            self.assertEqual(self.align.good,0)
            self.assertIn('yaw',self.align.status)
        print('Recreated pose at %.3f'%self.c.x,self.align.rows,self.align.status)
        self.c.angle=math.radians(1.)
        for i in range(14,18):self.assertFalse(self.frame(i))
        self.assertTrue(self.frame(18))
        self.assertEqual(self.c.mode,'TRACK')

    def test_real_loss_stops(self):
        for i in range(1,4):self.assertFalse(self.frame(i,True))
        with self.assertRaisesRegex(SystemExit,'pair gap'):self.frame(4,True)

    def test_yaw_still_not_accepted(self):
        with self.assertRaisesRegex(SystemExit,'distance.*yaw'):
            for i in range(1,36):self.assertFalse(self.frame(i))

    def test_direction_and_speed(self):
        for sign in [1,-1]:
            self.c.angle=sign*math.radians(3.3)
            self.c.y=-sign*.003
            self.c.rate=sign*.6
            left,right=self.c.command(.02,2,None,cap=30,align=True)
            self.assertEqual(left+right,60)
            self.assertGreaterEqual(sign*(left-right),4)

    def test_wrong_lane_or_width(self):
        msg=self.sim.frame(0.,0.,'')
        p=detect(msg)
        hits=[(k,l,1) for k,l,r in p.points]+[(k,r,0) for k,l,r in p.points]
        verify=road.verify_alignment_pair
        widths=self.align.widths
        self.assertGreater(verify(p,widths,0.,0.,1,hits),0)
        self.assertEqual(verify(p,widths,0.,0.,0,hits),0)
        self.assertEqual(verify(p,widths,0.,.4,1,hits),0)
        self.assertEqual(verify(p,{k:w*.7 for k,w in widths.items()},0.,0.,1,hits),0)

    def test_task1_from_reported_pose(self):
        course=road.Course(10)
        course.step=1
        course.turn=self.turn
        c=self.c
        course.crossed(0,c)
        self.assertIsNone(course.align)
        self.assertEqual(course.phase,'TASK1_CENTER')
        for i in range(13):
            c.x+=.015
            p=detect(self.sim.frame(-.003,math.radians(3.3),''))
            c.observe(p,.035)
            course.final_frame(c,p,.035)
            self.assertEqual(course.cap(c),30)
        self.assertGreater(c.x,7.848)
        for i in range(20):
            c.x+=.015
            p=detect(self.sim.frame(0.,0.,''))
            c.observe(p,.035)
            course.final_frame(c,p,.035)
        course.complete()
        self.assertEqual(course.cap(c),80)

    def test_last_metre_without_stripes(self):
        # A live, textured surface remains visible, without a shortening cue.
        s=Sim(width=.4,noise=6,fault='blank',at=9.01)
        s.obstacles=[(x+.26,y) for x,y in s.obstacles]
        self.assertEqual(s.run('full','80'),1)
        log=s.out.getvalue().split('TASK1 CENTER -> TRACK')[1]
        self.assertIn('TASK1 TRACK',log)
        self.assertIn('reason=ramp',log)
        self.assertIn('mean=80 reason=cruise',log)
        end=log.split('END TAPE | X=')[1]
        self.assertTrue(9<=float(end.split('m')[0])<9.10)
        self.assertIn('pairs + IMU + encoders',end)
        self.assertIn('line loss',end)
        self.assertIn('mean=80 reason=end-hold',end)
        self.assertAlmostEqual(s.cut,10.,delta=.035)
        print(*[line for line in log.splitlines() if line.startswith(('END TAPE','FINISH'))],sep='\n')

    def test_no_early_hold(self):
        s=Sim(noise=6,fault='blank',at=8.87)
        with self.assertRaisesRegex(SystemExit,'outside finish window'):
            s.run('full','80')
        self.assertLess(s.cut,9.)
        self.assertNotIn('END TAPE',s.out.getvalue())

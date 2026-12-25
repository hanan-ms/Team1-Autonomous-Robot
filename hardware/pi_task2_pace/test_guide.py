"""Regression checks for odometry ahead of actual sideways displacement."""
import math
import unittest
from unittest.mock import patch
from dataclasses import replace
from simulation import Sim
from center import detect
from road import edge_position,target_rows
from live import StripeLoss


class ReducedTravel(Sim):
    def __init__(self):
        super().__init__(width=.40)
        self.obstacles=[(x+.26,y) for x,y in self.obstacles]

    def sleep(self,dt):
        y=self.y
        super().sleep(dt)
        if self.moving and abs(self.h)>.09:
            # Stress case only. Actual lateral motion is unmeasured on Pi.
            self.y=y+.86*(self.y-y)
            self.pose_queue[-1]=(self.t,self.y,self.h)


class GuideTests(unittest.TestCase):
    def test_no_edge_correction_reproduces_stop(self):
        s=ReducedTravel()
        with patch('road.edge_position',return_value=None):
            with self.assertRaisesRegex(StripeLoss,'target lane not confirmed') as err:
                s.run('first','80')
        print('Synthetic baseline',str(err.exception))
        self.assertAlmostEqual(s.cut,3.74,delta=.06)
        self.assertLess(s.y,.37)
        self.assertNotIn('LOCK LEFT',s.out.getvalue())

    def test_correct_both_directions(self):
        for pwm in (32,80):
            s=ReducedTravel()
            self.assertEqual(s.run('full',str(pwm)),1)
            self.assertGreater(s.clearance,0)
            self.assertAlmostEqual(s.cut,10.,delta=.035)
            for side,center in [('LEFT',.40),('RIGHT',0.)]:
                line=next(v for v in s.out.getvalue().splitlines() if v.startswith('LOCK '+side))
                x=float(line.split('X=')[1].split()[0])
                _,y,h=min(s.history,key=lambda row:abs(row[0]-x))
                self.assertLess(abs(y-center),.012)
                self.assertLess(abs(math.degrees(h)),2)
                print('Reduced travel',pwm,line)

    def test_partial_target_is_entry_only(self):
        p=detect(Sim().frame(.40,0.,''))
        p=replace(p,points=p.points[::3])
        self.assertTrue(p.sparse)
        support=[set(),set(range(70,89)),{k for k,_,_ in p.points}]
        self.assertTrue(target_rows(support,0,p,entry=True))
        self.assertFalse(target_rows(support,0,p))
        self.assertFalse(target_rows(support,1,p,entry=True))
        support[2]=set(range(70,78))
        self.assertFalse(target_rows(support,0,p,entry=True))

    def test_incompatible_single_edge(self):
        widths={k:420+(k-82)*10 for k in range(70,91)}
        self.assertIsNone(edge_position([],widths,0,.25))
        self.assertIsNone(edge_position([(k,180,2) for k in widths],widths,0,.25))
        self.assertIsNone(edge_position([(k,180,0) for k in widths],widths,0,.25))
        self.assertIsNone(edge_position([(k,200+(-1)**k*20,2) for k in widths],widths,0,.25))

"""Closed course, one operator confirmation, no reference target or device."""
import math
import unittest
from unittest.mock import patch
from types import SimpleNamespace as NS
import sys
from simulation import Sim
from road import Course
import live, hardware


class RaceTests(unittest.TestCase):
    def run_course(self,empty,until,*,mode='full',shift=0.,far_until_second=False):
        s=Sim(width=.4)
        s.obstacles=[(x+shift,y) for x,y in s.obstacles]
        orig=s.poll
        prompts=[]
        def answer(prompt):
            prompts.append(prompt)
            return 'GO80'
        def poll():
            item=orig()
            if item is None:return
            if s.x<until:return item[0],empty
            if far_until_second and 4.1<s.x<6.16:return item[0],math.inf
            return item
        s.poll=poll
        with patch.object(live,'stationary',side_effect=AssertionError),patch.object(
              live,'probe',side_effect=AssertionError):
            try:s.run(mode,'80',reply=answer)
            finally:
                print('Initial',empty,'until',until,'shift',shift,'at',round(s.x,3))
                print(*[line for line in s.out.getvalue().splitlines() if line.startswith(
                    ('WAIT','CHANGE ','RANGE ACQUIRED','LOCK ','FINISH','END TAPE'))],sep=chr(10))
        self.assertEqual(prompts,['Type GO80: '])
        self.assertFalse('25 samples' in s.out.getvalue())
        self.assertGreater(s.clearance,0)
        self.assertIn('LOCK LEFT',s.out.getvalue())
        self.assertEqual('LOCK RIGHT' in s.out.getvalue(),mode=='full')
        self.assertAlmostEqual(s.cut,10 if mode=='full' else 5,delta=.035)
        return s

    def test_initial_timeout(self):
        s=self.run_course(None,.45)
        self.assertIn('RANGE ACQUIRED',s.out.getvalue())
        self.assertTrue(all(l+r<=64 for (_,l,r),(x,_,_) in zip(s.commands,s.history) if x<.45))
        self.assertTrue(any(max(l,r)==80 for _,l,r in s.commands))

    def test_late_return(self):
        self.run_course(None,2.16)
        self.run_course(None,2.42,shift=.26)
        self.run_course(math.inf,2.16)

    def test_both_late(self):
        s=self.run_course(None,2.16,far_until_second=True)
        turns=[line for line in s.out.getvalue().splitlines() if line.startswith('CHANGE ')]
        self.assertEqual(len(turns),2)
        self.assertTrue(all('PWM 30' in line for line in turns))

    def test_active_far(self):
        s=self.run_course(math.inf,1.3,mode='first')
        self.assertTrue(any(max(l,r)==80 for (_,l,r),(x,_,_) in zip(s.commands,s.history) if x<1.3))

    def test_missing_continues(self):
        s=Sim(fault='unplugged',at=0.)
        with self.assertRaisesRegex(SystemExit,'no live distance'):s.run('full','80')
        self.assertTrue(s.commands)
        self.assertLessEqual(max(l+r for _,l,r in s.commands),64)
        self.assertLess(s.cut,2.51)
        self.assertNotIn('CHANGE LEFT',s.out.getvalue())
        print('Continuous timeout, stop requested at',round(s.cut,3))

    def test_interlocks(self):
        for fault in ('too_close','no_stream','gyro','stale'):
            s=Sim(fault=fault,at=0.)
            with self.assertRaisesRegex(SystemExit,'STOP'):s.run('full','80')
            self.assertFalse(s.commands)
        s=Sim()
        self.assertEqual(s.run('full','80',reply='GO32'),0)
        self.assertFalse(s.commands)

    def test_no_turn_from_old_range(self):
        c=NS(x=0.,travel=0.,mode='TRACK',rate=0.,angle=0.,y=0.,base=48.,limit=80)
        pair=NS(points=[(k,0,350) for k in range(10)],sparse=False)
        for speed,reason in ((.61,'too fast'),(.36,'not confirmed')):
            course=Course(5)
            for i,d in enumerate([1.57,1.53,1.49]):
                c.x=3.7-d
                course.ping(.09*i,d,c)
            with self.assertRaisesRegex(SystemExit,reason):
                if speed<.40:
                    course.ping(.3,None,c)
                    course.ping(.4,None,c)
                    course.check(.52,c,pair,speed)
                else:course.check(.185,c,pair,speed)
            self.assertIsNone(course.turn)

    def test_ceiling(self):
        for base in range(30,81):
            for delta in range(-30,31):
                l,r=hardware.pwm_pair(delta,base,80,turn=True)
                self.assertTrue(23<=min(l,r)<=max(l,r)<=80)
        for value,ceiling,good in [(80,80,True),(81,80,False),(80,70,False),(85,85,True),(86,85,False),(90,90,True),(91,90,False)]:
            sent=[]
            bus=NS(write_byte_data=lambda *a:None,close=lambda:None,
                   write_i2c_block_data=lambda a,r,d:sent.append(d))
            pipe=NS(poll=lambda wait:True,send=lambda msg:None,close=lambda:None)
            def receive():
                if not hasattr(pipe,'done'):
                    pipe.done=True
                    return (10.,value,77)
                raise EOFError
            pipe.recv=receive
            with patch.dict(sys.modules,{'smbus':NS(SMBus=lambda n:bus)}),patch.object(
                hardware.time,'sleep'),patch.object(hardware,'now',return_value=10.),patch.object(
                hardware.signal,'signal'),patch.object(hardware.signal,'SIGHUP',1,create=True):
                if good:hardware.motor(pipe,40,ceiling)
                else:
                    with self.assertRaises(RuntimeError):hardware.motor(pipe,40,ceiling)
            self.assertEqual(sent[-1],[0]*4)
            self.assertEqual(any(x[0] for x in sent),good)


if __name__=='__main__':unittest.main()

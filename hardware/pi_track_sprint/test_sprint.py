"""Synthetic timing and full-run checks. No real I2C, camera, or motors."""
from contextlib import redirect_stdout
from unittest.mock import patch
import io
import math
import re
import unittest
import hardware as hw
from center import Center
from test_finish import Route


def sampled_run(speed,phase,skew,transfer):
    # Hypothesis only: counters refresh every 10 ms, with the read
    # straddling a refresh on one side. Two-second linear acceleration.
    clock=0.
    def distance(t):
        return speed*(t*t/4 if t<2 else t-1)
    def snapshot(bus):
        nonlocal clock
        clock+=transfer
        return tuple(round(k*distance(.010*math.floor((clock+phase-off)/.010)))
                     for off,k in zip(skew,(7031,-7071)))
    reader=hw.WheelReader(None,slow=True,verify_motion=True)
    with patch.object(hw,'now',lambda:clock),patch.object(hw,'enc',snapshot):
        for i in range(210):
            clock=i*.0201
            before,old=reader.previous,reader.last_time
            counts=reader.read()
            assert counts==reader.reads[-1]
            assert reader.max_ms<=16
            if old is not None:
                assert max(map(abs,hw.delta(counts,before)))<=20+6500*(reader.last_time-old)
    return reader


def sweep(speed):
    completed=0
    for phase in range(0,100,5):
        for skew in ((0,0),(.001,0),(0,.001)):
            for transfer in (.00175,.00185,.002):
                try:
                    with redirect_stdout(io.StringIO()):
                        sampled_run(speed,phase*.0001,skew,transfer)
                except SystemExit:
                    continue
                completed+=1
    return completed


class SprintTests(unittest.TestCase):
    def test_sweep(self):
        for speed in (.62,.74,.77,.79,.82):
            passed=sweep(speed)
            print('Simulated refresh at',speed,'m/s completed',passed,'of 180')
            self.assertEqual(passed,180)

    def test_late_update_must_be_confirmed(self):
        # Third snapshot crosses the old bound but is not a control input.
        for split in (False,True):
            for error in ('','more','reverse','timeout','oversize'):
                with self.subTest(split=split,error=error):
                    r=hw.WheelReader(None,slow=True,verify_motion=True)
                    r.previous=(1000,-1000)
                    r.last_time=.0235
                    r.anchor=((885,-885),.0035)
                    time=[.040]
                    target=(1174,-1174)
                    seq=[(1115,-1115),(1115,-1174) if split else target,target,target,target]
                    if error=='more':seq[-1]=(1200,-1200)
                    if error=='reverse':seq[-1]=(1150,-1150)
                    if error=='oversize':seq[1:]=[(1230,-1230)]*4
                    def sample(bus):
                        time[0]+=.010 if len(seq)==1 and error=='timeout' else .00175
                        return seq.pop(0)
                    with patch.object(hw,'now',lambda:time[0]),patch.object(hw,'enc',sample):
                        if error:
                            with self.assertRaises(SystemExit):r.read()
                            self.assertEqual((r.previous,r.last_time,r.confirmed),((1000,-1000),.0235,0))
                        else:
                            self.assertEqual(r.read(),target)
                            self.assertEqual((r.fifth_reads,r.confirmed),(1,1))
                            self.assertLessEqual(174,r.last_confirmation[1][2])

    def test_goal_crossing(self):
        for pwm in (80,90,95,100):
            sim=Route(bias=.01,drift=.25)
            sim.drive(pwm=pwm)
            out=sim.out.getvalue()
            match=re.search(r'TARGET STOP .*previous=([\d.]+)m request=([\d.]+)m',out)
            self.assertIsNotNone(match)
            before,request=map(float,match.groups())
            self.assertLess(before,10)
            self.assertGreaterEqual(request,10)
            self.assertLess(request,10.022)
            self.assertEqual(max(sim.commands[-1][1:]),pwm)
            self.assertLess(max(abs(y) for x,y,h in sim.history),.02)
            print('SPRINT simulation PWM',pwm,*[line for line in out.splitlines()
                  if line.startswith(('TARGET STOP','FINISH estimated','ROLL estimated'))])

    def test_boost_needs_lock(self):
        for locked,slow,hold,expected in ((4,False,False,50.72),(3,False,False,50.48),
                                         (4,True,False,30.),(4,False,True,50.)):
            c=Center(0.,0.,26.5,100)
            c.mode,c.locked,c.base='TRACK',locked,50.
            c.command(.02,5,0.,slow,taper=False,hold=hold,boost=True)
            self.assertAlmostEqual(c.base,expected)

    def test_failure_not_goal(self):
        s=Route(12.,3.,'stall')
        with self.assertRaises(SystemExit):s.drive(pwm=100)
        self.assertLess(s.cut,4.)
        self.assertNotIn('TARGET STOP',s.out.getvalue())
        self.assertNotIn('FINISH estimated',s.out.getvalue())


if __name__=='__main__':unittest.main()

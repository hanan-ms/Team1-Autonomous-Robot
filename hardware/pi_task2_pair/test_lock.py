"""Closed-course checks of new lane identity and live sonar reacquisition."""
import math
import unittest
from types import SimpleNamespace as NS
from center import Center,detect
from road import Align
from simulation import Sim


class LockTests(unittest.TestCase):
    def test_confirm_both_lanes(self):
        s=Sim(width=.4)
        self.assertEqual(s.run('full','80'),1)
        lines=s.out.getvalue().splitlines()
        events=[line.split(' |')[0] for line in lines if line.startswith(('CHANGE ','ALIGN ','LOCK '))]
        self.assertEqual(events,['CHANGE LEFT','ALIGN LEFT','LOCK LEFT',
                                 'CHANGE RIGHT','ALIGN RIGHT','LOCK RIGHT'])
        for side,goal in [('LEFT',.4),('RIGHT',0.)]:
            start,lock=[float(next(line for line in lines if line.startswith(key+' '+side+' |')).split(
                        'X=')[1].split()[0]) for key in ('ALIGN','LOCK')]
            self.assertGreater(lock-start,.075)
            section=[(l,r) for (_,l,r),(x,y,h) in zip(s.commands,s.history) if start+.015<x<lock-.015]
            self.assertTrue(section)
            self.assertTrue(all(l+r==60 for l,r in section))
            x,y,h=min(s.history,key=lambda row:abs(row[0]-lock))
            self.assertLess(abs(y-goal),.012)
            self.assertLess(abs(math.degrees(h)),2.)
            print('Actual sim pose at',side,round(x,3),round(y,4),round(math.degrees(h),2))

    def test_no_lock_from_old_pair_or_rotation(self):
        sim=Sim()
        msg=sim.frame(.4,0.,'')
        pair=detect(msg)
        turn=NS(reference={k:r-l for k,l,r in pair.points},step=0,name='LEFT')
        for reason in ['rate','angle','lateral','old','short','stale']:
            c=Center(0.,0.,26.5,80)
            a=Align(turn,0.,c)
            for i in range(1,5):
                c.x=i*.023
                self.assertFalse(a.frame(.07*i,c,msg,pair,.03))
            self.assertEqual(a.good,4)
            if reason=='rate':c.rate=8
            if reason=='angle':c.angle=math.radians(2.2)
            if reason=='lateral':c.y=.018
            image=sim.frame(.4,0.,'no_third') if reason=='old' else msg
            if reason=='short':c.x=.07
            self.assertFalse(a.frame(.35,c,image,pair,.15 if reason=='stale' else .03))
            self.assertEqual(c.mode,'CENTER')
            if reason!='short':self.assertEqual(a.good,0)

    def test_late_echo_two_lanes(self):
        s=Sim(width=.40)
        orig=s.poll
        def poll():
            item=orig()
            if item and (s.x<2.16 or 3.46<s.x<6.16):return item[0],None
            return item
        s.poll=poll
        self.assertEqual(s.run('full','80'),1)
        lines=s.out.getvalue().splitlines()
        for kind in ['WAIT FOR RANGE','RANGE ACQUIRED','CHANGE ','LOCK ']:
            self.assertEqual(sum(line.startswith(kind) for line in lines),2)
        print(*[line for line in lines if line.startswith(('WAIT','RANGE ACQUIRED','CHANGE ',
                    'ALIGN ','LOCK ','FINISH '))],sep=chr(10))
        self.assertGreater(s.clearance,0.)
        self.assertAlmostEqual(s.cut,10.,delta=.035)

    def test_no_second_turn_if_no_confirmation(self):
        s=Sim(width=.4,fault='unplugged',at=3.42)
        with self.assertRaisesRegex(SystemExit,'no live distance'):s.run('full','80')
        self.assertIn('LOCK LEFT',s.out.getvalue())
        self.assertNotIn('CHANGE RIGHT',s.out.getvalue())
        self.assertLess(s.cut,6.52)
        self.assertGreater(s.cut,6.45)
        print('No second range, stop requested at',round(s.cut,3))


if __name__=='__main__':unittest.main()

"""Model the reported poses and contrast loss, without using a recorded frame."""
import math
import unittest
import numpy as np
from simulation import Sim
from road import marks
from center import detect
from live import StripeLoss
from preview import overlay
from preview import TurnWindow
from unittest.mock import MagicMock,patch


class Faded(Sim):
    def frame(self,y,h,issue):
        m=super().frame(y,h,issue)
        if abs(h)>math.radians(6):
            a=np.frombuffer(m.data,np.uint8).reshape(480,640).copy()
            a[a==35]=143
            m.data=a.tobytes()
        return m


class StripeTests(unittest.TestCase):
    def setUp(self):
        p=detect(Sim().frame(0.,0.,''))
        self.ref={k:r-l for k,l,r in p.points}

    def test_faint_at_reported_poses(self):
        s=Faded()
        for lateral,degrees in ((.002,10.),(.026,17.7),(.061,24.1)):
            h=math.radians(degrees)
            m=s.frame(lateral,h,'')
            dbg={}
            counts=marks(m,self.ref,lateral+.145*math.sin(h),h,debug=dbg)
            print('Synthetic faint tape yaw',degrees,'raw',dbg['direct'],'used',counts)
            self.assertEqual(dbg['direct'],[0,0,0])
            self.assertGreaterEqual(counts[1],5)
            self.assertEqual(len(overlay(m,None,dbg)),640*480*3+len(b'P6\n640 480\n255\n'))
        self.assertGreaterEqual(counts[2],5)

    def test_floor_seam_and_isolated_hits(self):
        m=Sim().frame(0,0,'blank')
        im=np.full((480,640),175,np.uint8)
        for k,w in self.ref.items():
            y=int(k*4.8)
            x=int(319.5-w/2)
            im[y:y+5,x-1:x+2]=90
            if k in (70,77,85):im[y:y+5,x-8:x+9]=143
        m.data=im.tobytes()
        self.assertLess(max(marks(m,self.ref,0,0)),5)

    def test_turn_preview_geometry(self):
        # Approximate visible slopes in the stationary view after stop.
        # Artificial intensities and widths, not a replay of raw pixels.
        m=Sim().frame(0,0,'blank')
        im=np.full((480,640),175,np.uint8)
        for row in range(305,455):
            k=(row-2)/4.8
            outer=round(162-13.8*(k-74))
            divider=round(558-3.3*(k-74))
            if outer>=9:im[row,outer-9:outer+9]=143
            im[row,divider-10:divider+10]=143
        m.data=im.tobytes()
        with patch.dict('sys.modules',{'tkinter':MagicMock()}):
            window=TurnWindow(24.1,6.1)
            window.update(m)
            print(window.status.config.call_args.kwargs['text'])
            counts=marks(m,window.ref,window.y,window.angle)
            self.assertGreaterEqual(counts[1],5)
            self.assertGreaterEqual(counts[2],5)
            self.assertEqual(counts[0],0)

    def test_recover_both_turns(self):
        s=Faded(width=.40)
        s.obstacles=[(x+.26,y) for x,y in s.obstacles]
        self.assertEqual(s.run('full','80'),1)
        text=s.out.getvalue()
        for token in ('ALIGN LEFT','LOCK LEFT','ALIGN RIGHT','LOCK RIGHT','FINISH'):
            self.assertIn(token,text)
        self.assertGreater(s.clearance,0)
        print(*[v for v in text.splitlines() if v.startswith(('CHANGE ','LOCK ','FINISH'))],sep=chr(10))

    def test_stop_diagnostic(self):
        s=Sim(fault='blank',at=2.55)
        with self.assertRaises(StripeLoss) as e:s.run('full','80')
        self.assertEqual(e.exception.debug['counts'],[0,0,0])
        self.assertIn('lost divider',str(e.exception))
        self.assertLess(s.cut,2.70)
        self.assertTrue(overlay(e.exception.msg,None,e.exception.debug).startswith(b'P6'))

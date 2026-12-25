"""Offline replay of timestamped encoder samples. No bus or motor access."""
import io
import struct
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch
import hardware as hw
from test_finish import Route


class PacketRoute(Route):
    """Simulate a delayed counter update with 2 ms bus transfers."""
    split=False
    def __init__(self,**kw):
        super().__init__(**kw)
        self.windows=0
        self.reads=0

    def send(self,cmd):
        super().send(cmd)
        self.windows+=1
        self.reads=0

    def read_i2c_block_data(self,addr,reg,count):
        if addr!=0x34 or not self.moving or self.cut is not None:
            return super().read_i2c_block_data(addr,reg,count)
        self.sleep(.002)
        self.reads+=1
        # One phase transition during cruise. Next burst straddles an
        # update, and its third transfer sees the same counter again.
        age=(.0075 if self.reads==1 else .0095) if self.windows==200 else 0.
        if self.windows==201 and self.reads==1:age=.0075
        if self.windows==201 and self.reads>=3:age=.002*(self.reads-2)
        left_age=.0095 if self.split and self.windows==201 and self.reads==2 else age
        return struct.pack('<4i',round((self.l-left_age*self.vl)*7031),0,
                           round(-(self.r-age*self.vr)*7071),0)


class EncoderTests(unittest.TestCase):
    # Only the first two snapshots of the failing burst are from the
    # terminal. Earlier counts, follow-up values and timing are synthetic.
    pair=[(12386,-12448),(12439,-12502)]

    def make_reader(self,verify=True,anchor=(12174,-12232)):
        r=hw.WheelReader(None,slow=True,verify_motion=verify)
        r.previous=(12280,-12340)
        r.last_time=.024
        r.anchor=(anchor,.004)
        return r

    def burst(self,r,pairs,delay=.002):
        clock=[.040]
        def sample(bus):
            clock[0]+=delay
            return pairs.pop(0)
        with patch.object(hw,'now',lambda:clock[0]),patch.object(hw,'enc',sample):
            return r.read()

    def test_marginal_step_needs_independent_confirmation(self):
        with self.assertRaisesRegex(SystemExit,'encoder step too large'):
            self.burst(self.make_reader(False),self.pair.copy())
        r=self.make_reader()
        self.assertEqual(self.burst(r,self.pair+[self.pair[-1]]),self.pair[-1])
        self.assertEqual((r.rechecked,r.confirmed,r.retries),(1,1,1))
        self.assertAlmostEqual(r.last_time,.046)
        self.assertAlmostEqual(r.last_confirmation[0][2],150)
        self.assertAlmostEqual(r.last_confirmation[1][2],163)

    # PWM 100 terminal at 4.74 m showed the previous counters, first two
    # reads and timing through read 2. Anchor and later reads are simulated.
    split_pair=[(33597,-33641),(33597,-33695)]
    caught=(33650,-33695)

    def split_reader(self):
        r=self.make_reader(anchor=(33390,-33436))
        r.anchor=(r.anchor[0],.00387)
        r.last_time=.02387
        r.previous=(33494,-33540)
        return r

    def test_split_followed_by_two_confirmations(self):
        for second in (self.split_pair[-1],(33650,-33641)):
            r=self.split_reader()
            data=[self.split_pair[0],second,self.caught,self.caught]
            self.assertEqual(self.burst(r,data,.00185),self.caught)
            self.assertEqual(data,[])
            self.assertEqual((r.split_checks,r.split_confirmed,r.retries),(1,1,2))
            original,verified=r.last_confirmation
            self.assertAlmostEqual(original[2],148.895)
            self.assertEqual(verified[0],[156,-155])
            self.assertLessEqual(max(map(abs,verified[0])),verified[2])
            if second==self.split_pair[-1]:
                self.assertEqual(original[0],[103,-155])

    def test_split_incomplete_or_unstable_stops(self):
        for tail in ([self.split_pair[-1]]*2, [self.caught,self.split_pair[-1]],
                     [(33692,-33695)]*2, [(33563,-33610)]*2,
                     [self.caught,(33640,-33695)]):
            with self.subTest(tail=tail):
                r=self.split_reader()
                with self.assertRaisesRegex(SystemExit,'encoder split'):
                    self.burst(r,self.split_pair+tail,.00185)
                self.assertEqual((r.split_checks,r.split_confirmed),(1,0))
                self.assertEqual(r.previous,(33494,-33540))
                self.assertEqual(r.last_time,.02387)

    def test_split_during_drive(self):
        s=PacketRoute()
        s.split=True
        s.drive(pwm=100)
        self.assertIn('SYNC | split checks=1 confirmed=1',s.out.getvalue())
        self.assertAlmostEqual(s.cut,10,delta=.025)

    def test_split_requires_motion_history_and_deadline(self):
        for mode in ('disabled','missing','large','timeout'):
            with self.subTest(mode=mode):
                r=self.split_reader()
                data=self.split_pair+[self.caught]*2
                if mode=='disabled':r.verify_motion=False
                if mode=='missing':r.anchor=None
                if mode=='large':data[1:]=[(33597,-33736)]*3
                if mode=='timeout':
                    r.last_time+=.0063
                    r.anchor=(r.anchor[0],r.anchor[1]+.0063)
                with self.assertRaisesRegex(SystemExit,'timeout' if mode=='timeout' else 'encoder step'):
                    self.burst(r,data,.005 if mode=='timeout' else .00185)
                self.assertEqual(r.previous,(33494,-33540))
                self.assertEqual(r.split_confirmed,0)

    def test_slow_reason_after_delayed_image(self):
        class Gap(Route):
            bumped=False
            def spin_once(self,timeout_sec):
                if self.x>1.60 and not self.bumped and self.t>=self.next:
                    # 64 + 65 ms reaches the 140 ms control tick, so
                    # one tick sees a 120 ms gap before the next frame.
                    self.next+=.065
                    self.bumped=True
                super().spin_once(timeout_sec)
        s=Gap()
        s.drive(distance=4,pwm=70)
        self.assertIn('reason=camera-gap',s.out.getvalue())
        self.assertAlmostEqual(s.cut,4,delta=.025)

    def test_faults_do_not_advance_the_counters(self):
        for pairs in (
            [(12536,-12442)]*2,[(12536,-12596)]*2,[(12121,-12178)]*2,
            self.pair+[(12492,-12556)],self.pair+[(12410,-12490)],
            [(12280,-12340),(12536,-12340)]*2):
            with self.subTest(pairs=pairs):
                r=self.make_reader()
                with self.assertRaises(SystemExit):self.burst(r,list(pairs))
                self.assertEqual(r.previous,(12280,-12340))
                self.assertEqual(r.last_time,.024)
                self.assertEqual(r.confirmed,0)
        with self.assertRaisesRegex(SystemExit,'encoder step too large'):
            self.burst(self.make_reader(anchor=(12140,-12200)),self.pair.copy())
        with self.assertRaisesRegex(SystemExit,'encoder step too large'):
            self.burst(self.make_reader(anchor=(12279,-12339)),self.pair.copy())
        with self.assertRaisesRegex(SystemExit,'encoder read timeout'):
            self.burst(self.make_reader(),self.pair.copy(),.009)

    def test_fault_output_and_rollover(self):
        with redirect_stdout(io.StringIO()) as out,self.assertRaises(SystemExit):
            self.burst(self.make_reader(),[(12536,-12596)]*2)
        for field in ('prev','raw M1/M3','step','dt=','bound=','read='):
            self.assertIn(field,out.getvalue())
        r=self.make_reader()
        r.previous=(2147483647,-2147483648)
        new=(-2147483648,2147483647)
        self.assertEqual(self.burst(r,[new,new]),new)

    def test_delayed_snapshot_during_drive(self):
        for pwm in (70,100):
            with self.subTest(pwm=pwm):
                s=PacketRoute()
                s.drive(pwm=pwm)
                text=s.out.getvalue()
                self.assertIn('FINISH estimated',text)
                self.assertAlmostEqual(s.cut,10,delta=.025)
                if pwm==100:self.assertIn('rechecked=1 confirmed=1',text)
                print('simulated PWM',pwm,*[line for line in text.splitlines()
                       if line.startswith(('Peak speed','ENC | rechecked','FINISH estimated'))])


if __name__=='__main__':unittest.main()

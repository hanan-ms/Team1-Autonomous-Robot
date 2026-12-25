import time, signal, struct, statistics as stats
import numpy as np
from time import monotonic as now
from pathlib import Path
from multiprocessing import get_context


config = Path(__file__).resolve().with_name("campus.json")

def stop(reason):
    raise SystemExit("STOP "+reason)

def interrupt(*_):
    raise KeyboardInterrupt

def rows(m,masks=None,levels=range(52,91,2),profiles=None,*,narrow=False,brightness=None):
    w,h = m.width,m.height
    c = {"rgb8":3,"bgr8":3,"rgba8":4,"bgra8":4,"mono8":1}[m.encoding]
    im = np.frombuffer(m.data,np.uint8).reshape(h,m.step)[:,:w*c].reshape(h,w,c)
    # Batch the original five-pixel samples, preserving the exact threshold.
    levels=tuple(levels)
    # Fractional levels in the extra scan denote real pixel rows.
    starts=np.floor(np.asarray(levels)*h/100+1e-8).astype(np.intp)
    indices=starts[:,None]+(np.arange(1,4) if narrow else np.arange(5))
    values=im[indices,:,:3].mean(axis=(1,3))
    bright=np.percentile(values,75,axis=1)
    if brightness is not None:brightness.update(zip(levels,bright))
    cuts=np.minimum(125,.60*bright)
    for y,mask,v in zip(levels,values<cuts[:,None],values):
        if profiles is not None:profiles[y]=v
        if masks is not None:
            masks[y]=mask
        edges = np.flatnonzero(np.diff(np.r_[False,mask,False]))
        yield y,[(a+b)/(2*w) for a,b in edges.reshape(-1,2)
                 if 0<a<b<w and .007*w<=b-a<=.12*w]

def stop_output(pwm):
    for attempt in range(3):
        try:
            pwm(0,0)
            print("STOP sent",flush=True)
            return
        except OSError as err:
            if attempt == 2:
                raise SystemExit("STOP unconfirmed - CUT MOTOR POWER: "+str(err))
            time.sleep(.01)

def guard_ticks(before,counts):
    left,right = map(abs,delta(counts,before))
    if max(left,right)>=50 and 5*min(left,right)<max(left,right):
        stop(f"wheel mismatch M1={left} M3={right}")

SPEED_STEPS = (70,75,80,85,90,95,100)

def motor(pipe, limit, ceiling=68):
    if type(ceiling) is not int or ceiling not in (68,*SPEED_STEPS):
        stop("invalid motor ceiling")
    from smbus import SMBus
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    b = SMBus(1)
    def pwm(l,r):
        b.write_i2c_block_data(0x34,31,[l,0,(-r)&255,0])
    try:
        pwm(0,0)
        b.write_byte_data(0x34,20,0)
        time.sleep(.5)
        b.write_byte_data(0x34,21,0)
        pwm(0,0)
        pipe.send("ready")
        end = expiry = now()+12
        first = True
        while True:
            if not pipe.poll(max(0,min(end,expiry)-now())):
                raise RuntimeError("motor watchdog expired")
            t,l,r = pipe.recv()
            if now()>=min(end,expiry) or not 0<=now()-t<=.09:
                raise RuntimeError("invalid or stale motor command")
            if not (type(l) is int and type(r) is int and 23<=l<=ceiling and 23<=r<=ceiling):
                raise RuntimeError("invalid or stale motor command")
            if first:
                end,first = now()+limit,False
            expiry = t+.14
            pwm(l,r)
    except (EOFError,KeyboardInterrupt):
        pass
    finally:
        try:
            stop_output(pwm)
        finally:
            b.close()
            pipe.close()

def enc(b):
    raw = bytes(b.read_i2c_block_data(0x34,60,16))
    return struct.unpack("<4i",raw)[::2]

def delta(a,b):
    return [(x-y+2**31)%2**32-2**31 for x,y in zip(a,b)]

class WheelReader:
    """Verify consecutive raw counter snapshots before any control or fusion."""
    def __init__(self, bus, slow=False, *, verify_motion=False):
        self.bus = bus
        self.tick_limit = 6500 if slow else 12000
        self.retries = 0
        self.max_ms = 0.
        self.previous = None
        self.last_time = None
        self.reads = []
        self.verify_motion=verify_motion
        self.anchor=None
        self.rechecked=0
        self.confirmed=0
        self.last_confirmation=None
        self.split_checks=self.split_confirmed=0
        self.fifth_reads=0

    def _split_candidate(self,first_end,current,end):
        # One wheel advanced within this burst while the other barely
        # changed. The first snapshot must itself fit the recent motion.
        if not self.verify_motion or self.anchor is None:
            return False
        first=self.reads[0]
        a,b=delta(current,first)
        if not ((abs(a)<=2 and -b>20) or (abs(b)<=2 and a>20)):
            return False
        first_step=delta(first,self.previous)
        first_limit=20+self.tick_limit*(first_end-self.last_time)
        step=delta(current,self.previous)
        limit=20+self.tick_limit*(end-self.last_time)
        return (0<first_end-self.last_time<=.060
                and max(map(abs,first_step))<=first_limit
                and self._supports_recheck(first_step,first,first_end,first_limit)
                and abs(sum(step))>20
                # Even a split below the per-wheel limit can corrupt the
                # next interval. Verify before advancing either baseline.
                and max(map(abs,step))<=limit+self.tick_limit*.006)

    def _caught_up(self,current,end,step,limit):
        # Both counters in this single fresh snapshot must have caught
        # up together. Never splice the two I2C reads or estimate counts.
        a,b=delta(current,self.reads[0])
        advanced=delta(self.reads[1],self.reads[0])
        idx=0 if abs(advanced[0])>2 else 1
        change=delta(current,self.reads[1])[idx]
        return (min(a,-b)>0 and abs(a+b)<=12 and abs(change)<=12
                and self._supports_recheck(step,current,end,limit,provisional=True))

    def _supports_recheck(self,step,current,end,limit,*,provisional=False):
        # An isolated high sample is never accepted. Only consider a
        # re-read when both wheels agree with previous forward travel.
        if not self.verify_motion or self.anchor is None:
            return False
        old,t0=self.anchor
        dt=self.last_time-t0
        if not .010<=dt<=.060:
            return False
        prev=delta(self.previous,old)
        long_step=delta(current,old)
        if (min(prev[0],-prev[1])<2500*dt or min(step[0],-step[1])<=0
                or abs(step[0]+step[1])>20
                or max(map(abs,step))>limit+self.tick_limit*.006):
            return False
        # Only a candidate may be marginal on the two-sample window.
        # No candidate changes the baseline or enters the controller.
        return max(map(abs,long_step))<=20+self.tick_limit*(end-t0)+(12 if provisional else 0)

    def read(self):
        start = now()
        self.reads = []
        recheck=None
        split=False
        elapsed=limit=0.
        step=None
        try:
            for i in range(5):
                if i==4:
                    # A fifth transfer is reserved for an already supported
                    # candidate. Never extend the original 16 ms deadline.
                    if not split and recheck is None:
                        break
                    if now()-start>.012:
                        stop('encoder read timeout')
                    self.fifth_reads+=1
                current = enc(self.bus)
                end = now()
                self.reads.append(current)
                self.max_ms = max(self.max_ms, 1000*(end-start))
                if end-start > .016:
                    stop("encoder read timeout")
                if i == 0:
                    first_end=end
                    continue
                if i==1 and self._split_candidate(first_end,current,end):
                    split=True
                    self.split_checks+=1
                    self.rechecked+=1
                    self.retries+=1
                    elapsed=end-self.last_time
                    limit=20+self.tick_limit*elapsed
                    step=delta(current,self.previous)
                    original=(step,elapsed,limit)
                    continue
                if split:
                    elapsed=end-self.last_time
                    limit=20+self.tick_limit*elapsed
                    step=delta(current,self.previous)
                    if not self._caught_up(current,end,step,limit):
                        stop('encoder split update not confirmed')
                    if i==2:
                        self.retries+=1
                        continue
                    a,b=delta(current,self.reads[-2])
                    if not (-2<=a<=12 and -2<=-b<=12):
                        stop('encoder split update unstable')
                    if (max(map(abs,step))>limit or
                            not self._supports_recheck(step,current,end,limit)):
                        if i==4:stop('encoder split update exceeds bound')
                        self.retries+=1
                        continue
                    self.split_confirmed+=1
                    self.confirmed+=1
                    self.last_confirmation=(original,(step,elapsed,limit))
                    self.anchor=(self.previous,self.last_time)
                    self.previous,self.last_time=current,end
                    return current
                # Allow real travel during the two I2C transfers. Never edit counts.
                pair_limit = 12 + 12000*(end-start)
                if max(map(abs,delta(current,self.reads[-2]))) > pair_limit:
                    if recheck is not None:
                        stop('encoder recheck inconsistent')
                    self.retries += 1
                    continue
                if self.previous is not None:
                    step = delta(current,self.previous)
                    elapsed = end-self.last_time
                    limit=20+self.tick_limit*elapsed
                    if recheck is not None:
                        # New samples must corroborate the original counts.
                        # Never wait out a spike or edit a measurement.
                        change=delta(current,recheck)
                        if (max(map(abs,change))>12 or min(change[0],-change[1]) < -2
                                or not self._supports_recheck(step,current,end,limit,provisional=True)):
                            stop('encoder recheck inconsistent')
                    if (max(map(abs,step))>limit or
                            (recheck is not None and not self._supports_recheck(step,current,end,limit))):
                        if (i==4 or (i==3 and recheck is None)
                                or not self._supports_recheck(step,current,end,limit,provisional=True)):
                            stop('encoder step too large')
                        if recheck is None:
                            recheck=current
                            original=(step,elapsed,limit)
                            self.rechecked+=1
                        self.retries+=1
                        continue
                    if recheck is not None:
                        self.confirmed+=1
                        self.last_confirmation=(original,(step,elapsed,limit))
                    self.anchor=(self.previous,self.last_time)
                self.previous,self.last_time = current,end
                return current
            stop("inconsistent encoder samples")
        except (SystemExit,OSError):
            print('ENC fault | prev',self.previous,'raw M1/M3',self.reads,
                  'step',step,'dt=%.2fms bound=%.1f ticks read=%.2fms' %
                  (1000*elapsed,limit,1000*(now()-start)),flush=True)
            raise

def gyro(b):
    raw = b.read_i2c_block_data(0x68,0x47,2)
    if len(raw)!=2:
        stop("short gyro sample")
    return int.from_bytes(bytes(raw),"big",signed=True)/131

class GyroReader:
    """Allow one bounded retry of a single failed transfer. Never reuse a rate."""
    def __init__(self,bus):
        self.bus = bus
        self.retries = self.max_ms = 0
        self.last_fault = float('-inf')

    def read(self):
        start = now()
        try:
            value = gyro(self.bus)
        except OSError as err:
            if err.errno!=121 or start-self.last_fault<1. or self.retries>=3:
                stop(f"gyro I2C fault errno={err.errno}, recoveries={self.retries}")
            self.last_fault = start
            if now()-start>.005:
                stop("gyro failure too slow for retry")
            time.sleep(.001)
            try:
                # A power interruption can reset the gyro scale or put it to sleep.
                if (self.bus.read_byte_data(0x68,0x75)!=0x74 or
                    self.bus.read_byte_data(0x68,0x6B)!=1 or
                    self.bus.read_byte_data(0x68,0x1B)!=0):
                    stop("IMU reset or wrong configuration")
                if now()-start>.008:
                    stop("gyro retry deadline")
                value = gyro(self.bus)
            except OSError as again:
                stop(f"gyro I2C retry failed errno={again.errno}")
            self.retries += 1
        elapsed = (now()-start)*1000
        self.max_ms = max(self.max_ms,elapsed)
        if elapsed>10:
            stop("gyro read exceeded 10 ms")
        return value

def bias(b):
    if b.read_byte_data(0x68,0x75)!=0x74:
        stop("IMU ID")
    b.write_byte_data(0x68,0x6B,1)
    time.sleep(.2)
    b.write_byte_data(0x68,0x1B,0)
    time.sleep(.4)
    rates = []
    for _ in range(120):
        rates.append(gyro(b))
        time.sleep(.01)
    if stats.pstdev(rates)>1 or abs(stats.mean(rates))>10:
        stop("keep still for IMU")
    return stats.mean(rates)

def steering_signal(e,yaw,rate,diff,base):
    return (18*e+.36*yaw)*base/32 + .055*rate + 6*diff

def pwm_pair(u,base,ceiling=68):
    if ceiling not in (68,*SPEED_STEPS) or not 23<=base<=ceiling:
        stop("invalid PWM request")
    cap = min(10,base-23) if ceiling>68 else min(10,base-23,68-base)
    u = max(-cap,min(cap,round(u)))
    # At the fast ceiling reduce the mean, retaining steering authority.
    if ceiling>68:
        base = min(base,ceiling-abs(u))
    return base+u,base-u

def steer(e,yaw,rate,diff,base):
    return pwm_pair(steering_signal(e,yaw,rate,diff,base),base)

def advisory(signal,base,y,sd,fused,gain=.5):
    """Task 1 comparison only. Positive y means left of the starting lane."""
    if not fused or not np.isfinite(y) or not 0 <= sd <= .02:
        return None
    correction = max(-1.,min(1.,gain*100*y))
    return pwm_pair(signal+correction,base)

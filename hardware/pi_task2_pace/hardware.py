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

def rows(m,masks=None,levels=range(52,91,2),profiles=None,*,narrow=False):
    w,h = m.width,m.height
    c = {"rgb8":3,"bgr8":3,"rgba8":4,"bgra8":4,"mono8":1}[m.encoding]
    im = np.frombuffer(m.data,np.uint8).reshape(h,m.step)[:,:w*c].reshape(h,w,c)
    # Batch the original five-pixel samples, preserving the exact threshold.
    levels=tuple(levels)
    # Fractional levels in the extra scan denote real pixel rows.
    starts=np.floor(np.asarray(levels)*h/100+1e-8).astype(np.intp)
    indices=starts[:,None]+(np.arange(1,4) if narrow else np.arange(5))
    values=im[indices,:,:3].mean(axis=(1,3))
    cuts=np.minimum(125,.60*np.percentile(values,75,axis=1))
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

def motor(pipe, limit, ceiling=68):
    if type(ceiling) is not int or ceiling not in (68,70,80,85,90):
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
    def __init__(self, bus, slow=False):
        self.bus = bus
        self.tick_limit = 6500 if slow else 12000
        self.retries = 0
        self.max_ms = 0.
        self.previous = None
        self.last_time = None
        self.reads = []

    def read(self):
        start = now()
        self.reads = []
        try:
            for i in range(4):
                current = enc(self.bus)
                end = now()
                self.reads.append(current)
                self.max_ms = max(self.max_ms, 1000*(end-start))
                if end-start > .016:
                    stop("encoder read timeout")
                if i == 0:
                    continue
                # Allow real travel during the two I2C transfers. Never edit counts.
                limit = 12 + 12000*(end-start)
                if max(map(abs,delta(current,self.reads[-2]))) > limit:
                    self.retries += 1
                    continue
                if self.previous is not None:
                    step = delta(current,self.previous)
                    elapsed = end-self.last_time
                    if max(map(abs,step)) > 20+self.tick_limit*elapsed:
                        stop("encoder step too large")
                self.previous,self.last_time = current,end
                return current
            stop("inconsistent encoder samples")
        except (SystemExit,OSError):
            print("ENC fault, raw M1/M3",self.reads,flush=True)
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

def pwm_pair(u,base,ceiling=68,*,turn=False):
    if ceiling not in (68,70,80,85,90) or not 23<=base<=ceiling:
        stop("invalid PWM request")
    cap = min(14 if turn else 10,base-23)
    u = max(-cap,min(cap,round(u)))
    # At the fast ceiling reduce the mean, retaining steering authority.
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

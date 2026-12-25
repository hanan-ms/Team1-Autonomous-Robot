"""Bounded finish on a straight course, only after seeing both tape ends approach."""
from collections import deque
import math
import numpy as np
from center import fit, FX, LANE
from hardware import stop, SPEED_STEPS


TARGET = 10.
WINDOW = 1.
MAX_TIME = 3.2


def exposed(msg):
    # Disappearance of the markings must not be a blacked-out camera.
    channels={'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4,'mono8':1}[msg.encoding]
    raw=np.frombuffer(msg.data,np.uint8).reshape(480,msg.step)
    pixels=raw[290:440:8,:640*channels].reshape(-1,640,channels)[:,::8,:3]
    level=pixels.mean(axis=2)
    return np.mean((level>16)&(level<248))>.60


class EndTape:
    """Keep a short live history. A short fit is evidence only, never a pose."""
    def __init__(self,pwm=70):
        if pwm not in SPEED_STEPS:
            stop('invalid finish PWM')
        self.history=deque(maxlen=10)
        self.start=None
        self.reference={}
        self.speeds=deque(maxlen=10)
        # Experimental cutoffs for the filtered encoder measurement.
        # This is a software envelope, not a hardware rating.
        self.ceiling=round(.60+.008*(pwm-70),3)
        self.end_limit=self.ceiling
        self.peak=0.
        self.peak_delta=0.
        self.blocker=''
        self.corrected=0

    def speed_check(self,state,speed):
        self.peak=max(self.peak,speed)
        if not math.isfinite(speed) or speed>self.ceiling:
            stop('track overspeed X=%.3fm v=%.4f limit=%.3f m/s' %
                 (state.x,speed,self.ceiling))

    @property
    def active(self):
        return self.start is not None

    def observe(self,t,pair,state,speed):
        if self.active:
            # Full measurements can still correct the pose but can never
            # restart the distance or time budget.
            if abs(pair.angle-state.angle)>.075:
                stop('end tape: new heading conflicts with IMU')
            return
        if (state.x<TARGET-WINDOW-.4 or state.mode!='TRACK'
                or abs(state.y)>.015 or abs(state.angle)>math.radians(2.5)):
            self.history.clear()
            self.speeds.clear()
            return
        if self.history and t-self.history[-1][0]>.15:
            self.history.clear()
            self.speeds.clear()
        self.history.append((t,pair,state.angle,state.y))
        self.speeds.append(speed)

    def consistent(self,points):
        diffs=[max(abs(l-self.reference[y][0]),abs(r-self.reference[y][1]))
               for y,l,r in points if y in self.reference]
        return len(diffs)>=5 and float(np.median(diffs))<=14 and max(diffs)<=25

    def gap_limit(self,state,gap,prior):
        # One 20 ms control interval between a soft gap and full slowdown.
        # Only on a stable final approach with recent full measurements.
        if (self.active or not TARGET-WINDOW<=state.x<TARGET
                or not .10<gap<.12 or len(self.history)<5
                or state.mode!='TRACK' or state.sparse
                or abs(state.y)>.015 or abs(state.angle)>math.radians(2.5)
                or abs(state.rate)>14 or abs(state.y+.15*math.sin(state.angle))>=state.room-.005):
            return 30.
        return 30.+max(0.,min(state.base,prior)-30.)*(.12-gap)/.02

    def check_tail(self,state,info):
        # The steering estimate is never updated here. A shrinking remnant
        # can only corroborate or veto an already confirmed end of tape.
        scans=[info.get(k,[]) for k in ('rows','secondary')]
        conflicts=[i for i,points in enumerate(scans) if len(points)>=5
                   and not self.consistent(points) and not (i==0 and self.joint(info))]
        if not conflicts:
            return True
        # Compare the same image rows, allowing for motion since the last
        # full pair. Require both detectors to see the same two boundaries.
        # A shift of one edge alone cannot be explained by yaw.
        _,_,angle,y0=self.history[-1]
        turn=FX*(math.tan(state.angle)-math.tan(angle))
        scans=[{y:(l,r) for y,l,r in points} for points in scans]
        matched=[]
        errors=[]
        unsupported=0
        rows=sorted(scans[0].keys() | scans[1].keys())
        for y in rows:
            if y<75 or y not in self.reference:
                unsupported+=1
                continue
            l,r=self.reference[y]
            shift=turn+(r-l)*(state.y-y0)/LANE
            edges=[scan[y] for scan in scans if y in scan]
            residuals=[max(abs(u-l-shift),abs(v-r-shift)) for u,v in edges]
            if len(edges)==2:
                errors.append(max(residuals))
                if (abs(shift)<=20 and max(residuals)<=25
                        and max(abs(u-v) for u,v in zip(*edges))<=5
                        and all(abs((v-u)-(r-l))<=14 for u,v in edges)):
                    matched.append(y)
                    continue
            # A false candidate must be contradicted by a good reading
            # in the other scan. Never ignore a shared contradiction.
            if abs(shift)>20 or min(residuals)>10:
                unsupported+=1
        typical=float(np.median(errors)) if errors else math.inf
        good=(len(matched)>=5 and matched[-1]>=86 and matched[-1]-matched[0]<12
              and typical<=10 and len(rows)-len(matched)<=2 and not unsupported)
        if good:
            self.corrected+=1
            return True
        self.blocker=('tail conflict %s common=%d consistent=%d median=%.1fpx '
                      'turn=%+.1fpx lateral=%+.1fmm' %
                      ('+'.join(('primary','local')[i] for i in conflicts),
                       len(errors),len(matched),typical,turn,(state.y-y0)*1000))
        return False

    def joint(self,info):
        # A thin longitudinal tile seam can split the primary pair. Only
        # discount a vertical interior mark if local contrast independently
        # recovers BOTH prior boundaries and agrees on the unaffected edge.
        local=info.get('secondary',[])
        if not self.consistent(local):
            return False
        by_row={y:(l,r) for y,l,r in local}
        primary=info.get('rows',[])
        if len(primary)<5 or not all(y in by_row for y,_,_ in primary):
            return False
        for i in (0,1):
            if (np.ptp([p[1+i] for p in primary])<=3 and
                    all(by_row[y][0]+20<p[i]<by_row[y][1]-20 and
                        abs(p[1-i]-by_row[y][1-i])<=4 for y,*p in primary)):
                return True
        return False

    def approaching(self,info):
        # Use the same fit as LIVE2, but only to identify two shortening
        # strips on matching rows near the bottom of the image.
        previous=self.history[-1][1].points
        self.reference={y:(l,r) for y,l,r in previous}
        tops=[p.points[0][0] for _,p,_,_ in self.history]
        far=min(tops)
        matched=False
        for key in ('rows','secondary'):
            partial,_=fit(info.get(key,[]),min_span=8)
            if partial is None:
                continue
            points=partial.points
            top,bottom=points[0][0],points[-1][0]
            if not (top>=75 and bottom>=86 and 8<=bottom-top<12
                    and top>=far+2 and bottom>=previous[-1][0]-3
                    and self.consistent(points)):
                return False
            matched=True
        if matched:
            return True
        # At 15 Hz a frame may skip the 8-11% interval. In that case
        # require visible recession in *accepted* pairs before loss.
        if not (tops[-1]>=76 and tops[-1]>=tops[-2]>tops[-3]
                and tops[-1]-far>=4 and previous[-1][0]>=86):
            return False
        for key in ('rows','secondary'):
            points=info.get(key,[])
            if points and points[0][0]<tops[-1]:
                return False
            if (len(points)>=5 and not self.consistent(points)
                    and not (key=='rows' and self.joint(info))):
                return False
        return True

    def accept_loss(self,t,state,left,right,info,msg,markov_age):
        remaining=TARGET-state.x
        self.blocker=''
        if not 0<remaining<=WINDOW:
            self.blocker='outside last metre'
            return False
        if info.get('reason') or 'ambiguous=' in info.get('local',''):
            self.blocker=info.get('reason') or 'ambiguous local scan'
            return False
        if not exposed(msg):
            self.blocker='bad exposure'
            return False
        if self.active:
            return self.check_tail(state,info)
        if len(self.history)<5 or t-self.history[-1][0]>.15:
            self.blocker='insufficient recent pairs'
            return False
        if not -.05<=markov_age<=.22:
            self.blocker='stale Markov update'
            return False
        if state.mode!='TRACK' or abs(state.y)>.015 or abs(state.angle)>math.radians(2.5):
            self.blocker='not centered or aligned'
            return False
        if not self.approaching(info):
            self.blocker='approaching ends not confirmed'
            return False
        # Center already fused these camera poses with gyro and wheel
        # motion. Do not reapply or replay old measurements as new ones.
        recent=list(self.history)[-5:]
        if (abs(state.angle-np.median([s[2] for s in recent]))>math.radians(1.5)
                or abs(state.y-np.median([s[3] for s in recent]))>.01):
            self.blocker='recent direction or position changed'
            return False
        # Freeze the reference before loss. A speed surge after loss
        # must never raise its own cutoff.
        cruise=float(np.median(self.speeds))
        self.end_limit=min(self.ceiling,cruise+.06)
        self.start=(t,state.travel,left-right)
        print('END TAPE | X=%.3fm remaining=%.3fm | last %d pairs + IMU + encoders'
              ' | cruise=%.3f limit=%.3f m/s' %
              (state.x,remaining,len(self.history),cruise,self.end_limit),flush=True)
        return True

    def guard(self,t,state,left,right,speed):
        self.peak=max(self.peak,speed)
        started,travel,difference=self.start
        remaining=TARGET-state.x
        if t-started>MAX_TIME or state.travel-travel>WINDOW or remaining>WINDOW:
            stop('end tape: travel or time limit')
        delta=abs((left-right)-difference)
        self.peak_delta=max(self.peak_delta,delta)
        faults=[]
        if not math.isfinite(speed) or not .18<=speed<=self.end_limit:
            faults.append('speed outside range')
        if not math.isfinite(delta) or delta>.025:
            faults.append('wheel mismatch')
        if faults:
            stop('end tape: %s | X=%.3fm v=%.4f range=0.18-%.4f m/s wheel delta=%.2f limit=25 mm' %
                 (' + '.join(faults),state.x,speed,self.end_limit,1000*delta))
        if abs(state.rate)>14 or abs(state.angle)>math.radians(3.5):
            stop('end tape: heading or turn rate')
        projected=state.y+max(.15,remaining)*math.sin(state.angle)
        if max(abs(projected),abs(state.y))>=state.room-.005:
            stop('end tape: projected lane edge')

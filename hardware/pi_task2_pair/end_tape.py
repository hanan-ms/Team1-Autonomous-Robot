"""Bounded finish from recent straight tracking after the second lane change."""
from collections import deque
import math
import numpy as np
from center import fit
from hardware import stop


TARGET = 10.
WINDOW = 1.
MAX_TIME = 5.


def floor_sample(msg):
    channels={'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4,'mono8':1}[msg.encoding]
    raw=np.frombuffer(msg.data,np.uint8).reshape(480,msg.step)
    pixels=raw[290:440:8,:640*channels].reshape(-1,640,channels)[:,::8,:3]
    return pixels.mean(axis=2)


def exposed(msg):
    level=floor_sample(msg)
    return np.mean((level>16)&(level<248))>.60


def floor_detail(msg):
    # Reject a featureless image on abrupt loss, even at normal exposure.
    tiles=np.split(floor_sample(msg),4,axis=1)
    return sum(np.ptp(np.percentile(tile,[10,90]))>=8 for tile in tiles)>=3


class EndTape:
    """Keep a short live history. A short fit is evidence only, never a pose."""
    def __init__(self):
        self.history=deque(maxlen=10)
        self.start=None
        self.reference={}
        self.abrupt=False
        self.blocker=''

    @property
    def active(self):
        return self.start is not None

    def observe(self,t,pair,state):
        if self.active:
            # Full measurements can still correct the pose but can never
            # restart the distance or time budget.
            if abs(pair.angle-state.angle)>.075:
                stop('end tape: new heading conflicts with IMU')
            return
        if (state.x<TARGET-WINDOW-.4 or state.mode!='TRACK'
                or abs(state.y)>.015 or abs(state.angle)>math.radians(2.5)):
            self.history.clear()
            return
        if self.history and t-self.history[-1][0]>.15:
            self.history.clear()
        self.history.append((t,pair,state.angle,state.y,state.travel))

    def residuals(self,points):
        return [max(abs(l-self.reference[y][0]),abs(r-self.reference[y][1]))
                for y,l,r in points if y in self.reference]

    def consistent(self,points):
        diffs=self.residuals(points)
        return len(diffs)>=5 and float(np.median(diffs))<=14 and max(diffs)<=25

    def check_tail(self,info):
        # Once the end is confirmed, rejected candidates can veto motion
        # but must never act as steering measurements. Only compare rows
        # that actually overlap the last accepted boundaries.
        for key in ('rows','secondary'):
            diffs=self.residuals(info.get(key,[]))
            if len(diffs)<5:
                continue
            far=sum(d>25 for d in diffs)
            if far<3 and np.median(diffs)<=14:
                continue
            if key=='rows' and self.joint(info):
                continue
            self.blocker=('%s edge conflict | shared=%d over25px=%d median=%.1fpx' %
                          (key,len(diffs),far,np.median(diffs)))
            return False
        return True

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
        tops=[item[1].points[0][0] for item in self.history]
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
            self.blocker='outside finish window'
            return False
        if info.get('reason') or 'ambiguous=' in info.get('local',''):
            self.blocker=info.get('reason') or 'ambiguous local scan'
            return False
        if not exposed(msg):
            self.blocker='bad exposure'
            return False
        if self.active:
            if self.abrupt and not floor_detail(msg):
                self.blocker='lost floor detail'
                return False
            return self.check_tail(info)
        if len(self.history)<5 or t-self.history[-1][0]>.15:
            self.blocker='insufficient recent tracking'
            return False
        if not -.05<=markov_age<=.22:
            self.blocker='stale Markov camera update'
            return False
        if (state.mode!='TRACK' or abs(state.y)>.015
                or abs(state.angle)>math.radians(2.5)):
            self.blocker='not centered or aligned'
            return False
        abrupt=not self.approaching(info)
        if abrupt:
            # No short pair at the end of the tape. Require a steady run of
            # full pairs and a live floor image without contradictory edges.
            if (not floor_detail(msg) or any(s[1].sparse for s in list(self.history)[-5:])
                    or not self.check_tail(info)):
                self.blocker=self.blocker or 'tape end unconfirmed'
                return False
        # Center already fused these camera poses with gyro and wheel
        # motion. Do not reapply or replay old measurements as new ones.
        recent=list(self.history)[-5:]
        if (abs(state.angle-np.median([s[2] for s in recent]))>math.radians(1.5)
                or abs(state.y-np.median([s[3] for s in recent]))>.01):
            self.blocker='recent heading or center changed'
            return False
        first,last=self.history[0],self.history[-1]
        self.approach=(last[4]-first[4])/max(.001,last[0]-first[0])
        if not math.isfinite(self.approach) or self.approach<.14:
            self.blocker='insufficient measured approach speed'
            return False
        self.timeout=min(MAX_TIME,remaining/self.approach*1.35+.2)
        self.abrupt=abrupt
        self.start=(t,state.travel,left-right)
        print('END TAPE | X=%.3fm remaining=%.3fm | last %d pairs + IMU + encoders | approach=%.3f | %s' %
              (state.x,remaining,len(self.history),self.approach,
               'line loss' if abrupt else 'tape end'),flush=True)
        return True

    def guard(self,t,state,left,right,speed):
        started,travel,difference=self.start
        remaining=TARGET-state.x
        if t-started>self.timeout or state.travel-travel>WINDOW or remaining>WINDOW:
            stop('end tape: travel or time limit')
        diff=abs((left-right)-difference)
        if diff>.025:
            stop('end tape: wheel difference %.1f mm at X=%.3f' % (diff*1000,state.x))
        if not .12<=speed<=self.approach+max(.12,.30*self.approach):
            stop('end tape: speed %.3f m/s vs approach %.3f at X=%.3f' %
                 (speed,self.approach,state.x))
        if abs(state.rate)>14 or abs(state.angle)>math.radians(3.5):
            stop('end tape: heading or turn rate')
        projected=state.y+max(.15,remaining)*math.sin(state.angle)
        if max(abs(projected),abs(state.y))>=state.room-.005:
            stop('end tape: projected lane edge')

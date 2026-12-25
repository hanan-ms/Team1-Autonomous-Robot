"""Two-lane straight course. Positive yaw and lateral displacement point left."""
import math
from collections import deque
from statistics import median
import numpy as np
from center import CX, FX, LANE, clip
from hardware import rows, stop, pwm_pair
from end_tape import exposed

OBSTACLES=(4.,8.)
TRACK_FROM=2.40
TRIGGER=1.50
LATEST=1.40
LENGTH=1.10
CLEAR=.80
# For the specified 4/8 m course, require a tracked, closing return
# within the known approach zone. Never turn from distance travelled.
ACQUIRE_BY=1.50
# Nominal motor commands, not velocities. The simulated slow profile is
# available for both a single change and the full run.
PROFILES={32:30,50:42,60:44,70:46,80:48,85:48,90:48}
MID_BOOST={85:8,90:12}


class Ranges:
    """Only fresh matching pings can request a switch. X can only veto it."""
    def __init__(self,offset=0.):
        if not math.isfinite(offset) or abs(offset)>.04:stop('invalid sonar correction')
        self.offset=offset
        self.last=self.pulse=self.closing=float('-inf')
        self.value=None
        self.estimate=None
        self.hits=deque(maxlen=5)
        self.ready=False

    def ping(self,t,d,x,step,turning):
        if not math.isfinite(t) or t<=self.last:stop('invalid sonar timestamp')
        if t-self.last>.18:self.hits.clear()
        while self.hits and t-self.hits[0][0]>.38:self.hits.popleft()
        self.last,self.value=t,d
        self.estimate=None
        self.ready=False
        if d is None:return
        if math.isnan(d):stop('invalid sonar sample')
        self.pulse=t
        calibrated=d+self.offset
        nearest=min(d,calibrated)
        if nearest<=CLEAR:stop('sonar obstacle %.2fm at X=%.3f'%(nearest,x))
        if turning:
            self.hits.clear()
            return
        if step==2:
            if nearest<1.45:stop('unexpected obstacle on final straight %.2fm'%nearest)
            return
        if nearest<LATEST:stop('late sonar %.2fm, no space to change'%nearest)
        if not math.isfinite(d) or max(d,calibrated)>TRACK_FROM:return
        if self.hits and t-self.hits[-1][0]>.23:self.hits.clear()
        self.hits.append((t,calibrated,x+calibrated))
        if len(self.hits)<3:return
        # Compare positions in road coordinates so forward travel does not
        # create artificial filter lag. Never substitute for a missing echo.
        position=median(h[2] for h in self.hits)
        use=[h for h in self.hits if abs(h[2]-position)<=.065]
        if len(use)<3 or use[-1]!=self.hits[-1]:return
        position=median(h[2] for h in use)
        if abs(position-OBSTACLES[step])>.60:
            stop('unexpected obstacle location X+range=%.2f'%position)
        self.estimate=position-x
        if abs(calibrated-self.estimate)<=.04 and use[0][1]-calibrated>=.012:
            self.closing=t
            self.ready=LATEST<=self.estimate<=TRIGGER and nearest<=TRIGGER

    def fresh(self,t):
        if t-self.last>.22:stop('sonar stream stale')
        if t-self.pulse>.42:stop('no sonar pulse')
        return self.ready and t-self.last<=.15

    def text(self):
        if self.value is None:return 'missing'
        if not math.isfinite(self.value):return 'out-of-range'
        return ('%.2fm'%self.value if self.estimate is None else
                '%.2fm filtered=%.2fm'%(self.value,self.estimate))


def scan_widths(reference):
    # The last straight frame supplies a perspective scale only. Look for
    # actual new pixels even on rows missing from that frame.
    k=np.array(sorted(reference))
    w=np.array([reference[i] for i in k])
    if len(k)<5 or np.ptp(k)<8:return reference
    d=k-k.mean()
    slope=float(d@(w-w.mean())/(d@d))
    if not 4.5<slope<18 or np.median(abs(w-w.mean()-d*slope))>6:return reference
    widths=dict(reference)
    for i in range(max(60,int(k.min())-6),min(93,int(k.max())+3)+1):
        width=w.mean()+slope*(i-k.mean())
        if 180<=width<=560:widths.setdefault(i,float(width))
    return widths


def local_strips(values):
    # Compare the dark centre against BOTH nearby flanks. Smooth across
    # seven pixels so a narrow floor seam is not counted as tape.
    sums=np.pad(values.cumsum(axis=1),((0,0),(1,0)))
    avg=(sums[:,7:]-sums[:,:-7])/7
    floor=np.minimum(avg[:,:-44],avg[:,44:])
    response=floor-avg[:,22:-22]
    dark=response>=np.maximum(14.,.13*floor)
    for mask,r,v,base in zip(dark,response,values,floor):
        points=[]
        for lo,hi in np.flatnonzero(np.diff(np.r_[False,mask,False])).reshape(-1,2):
            if not (0<lo<hi<len(mask) and 7<=hi-lo<=43):continue
            band=r[lo:hi]
            if np.count_nonzero(band>=band.max()*.5)<7:continue
            # Smoothing broadens fine dark seams. Measure the actual
            # support in the original row before treating it as tape.
            raw=v[lo+25:hi+25]
            if np.count_nonzero(raw<=base[lo:hi]-max(12.,.5*band.max()))<7:continue
            points.append((lo+hi-1)*.5+25)
        yield points


def marks(msg,reference,y,angle,*,with_rows=False,debug=None):
    """Project the three physical stripes onto each row of this live frame.
    Use the width measured immediately before THIS turn, never a saved lane.
    Counts have fixed IDs: right outside, divider, left outside.
    """
    if not exposed(msg):stop('camera exposure during turn')
    profiles={}
    widths=scan_widths(reference)
    levels=tuple(sorted(widths))
    hits=[[],[],[]]
    projections={}
    for k,_ in rows(msg,levels=levels,profiles=profiles,narrow=True):
        v=profiles[k]
        dark=v<min(145,.78*np.percentile(v,75))
        ends=np.flatnonzero(np.diff(np.r_[False,dark,False])).reshape(-1,2)
        strips=[]
        for a,b in ends:
            if not (6<=b-a<=43 and a>=7 and b<=633):continue
            flank=min(v[a-7:a].mean(),v[b:b+7].mean())
            if flank-v[a:b].mean()>=18:strips.append((a+b-1)*.5)
        w=widths[k]/math.cos(angle)
        for j,edge in enumerate((-.20,.20,.60)):
            expected=CX+FX*math.tan(angle)+w*(y-edge)/LANE
            projections[k,j]=expected
            candidates=[z for z in strips if abs(z-expected)<min(88,.235*w)]
            if len(candidates)==1:hits[j].append((k,candidates[0]-expected))
    # Reject scatter, even when many dark pixels are present.
    support=[]
    for group in hits:
        if not group:
            support.append(set())
            continue
        mid=median(d for _,d in group)
        use=[k for k,d in group if abs(d-mid)<12]
        support.append(set(use) if use and max(use)-min(use)>=4 else set())
    direct=list(map(len,support))
    # A single strip can guide an ongoing crossing. Only two verified
    # boundaries in the same frame may qualify for lane acquisition.
    recover=[j for j in range(3) if direct[j]<5 and
             sum(30<projections[k,j]<610 for k in levels)>=5]
    if recover:
        local={j:[] for j in recover}
        for k,points in zip(levels,local_strips(np.stack([profiles[k] for k in levels]))):
            for j in recover:
                xp=projections[k,j]
                candidates=[v-xp for v in points if abs(v-xp)<min(84,.23*widths[k])]
                if len(candidates)==1:local[j].append((k,candidates[0]))
        for j,group in local.items():
            if len(group)<5:continue
            mid=median(d for _,d in group)
            keep=[(k,d) for k,d in group if abs(d-mid)<=10.]
            use={k for k,_ in keep}
            if len(use)>=max(5,len(group)*.65) and max(use)-min(use)>=5:
                hits[j]=keep
                support[j]=use
    if debug is not None:
        debug.clear()
        debug.update(direct=direct,counts=list(map(len,support)),
                     expected=[(k,v) for (k,j),v in projections.items() if 3<=v<637],
                     used=[(k,projections[k,j]+d,j) for j,group in enumerate(hits)
                           for k,d in group if k in support[j]])
    return support if with_rows else list(map(len,support))


def target_rows(support,step,pair,*,entry=False):
    """The divider and the NEW outer edge must support the same image rows."""
    if pair is None or (pair.sparse and not entry):return False
    common=support[1] & support[2 if step==0 else 0] & {k for k,_,_ in pair.points}
    if pair.sparse:
        return len({int(k)//2 for k in common})>=5 and max(common)-min(common)>=12
    return len(common)>=5 and max(common)-min(common)>=4


def edge_position(points,widths,step,heading):
    """Axle displacement from slope of the new outer line vs live perspective.
    Fit the intercept separately so a yaw / focal error is not a lane offset.
    This estimate can trim a crossing, never grant a lane lock.
    """
    index=2 if step==0 else 0
    samples=[(widths[k],v) for k,v,i in points if i==index and k in widths]
    if len(samples)<8:return None
    w,x=np.asarray(samples).T
    if np.ptp(w)<94:return None
    d=w-w.mean()
    slope=float((d@x)/(d@d))
    origin=x.mean()-slope*w.mean()
    if abs(origin-CX-FX*math.tan(heading))>80:return None
    if np.percentile(abs(x-origin-slope*w),85)>3.8:return None
    return ((.60 if step==0 else -.20)-LANE*step+
            LANE*math.cos(heading)*slope-.145*math.sin(heading))


def verify_alignment_pair(pair,reference,heading,y,step,used):
    """Only after a confirmed crossing. Check a fresh straight fit against
    projected edges and actual stripe observations at their own levels."""
    if pair is None or pair.sparse or abs(pair.angle-heading)>math.radians(4):
        return 0
    measured={k:(l,r) for k,l,r in pair.points}
    left,right=(2,1) if step==0 else (1,0)
    # The crossing detector may see the two edges at different depths.
    # Require both to match actual pixels from the straight detector.
    matches={left:set(),right:set()}
    for k,x,j in used:
        if j in matches and k in measured and abs(x-measured[k][int(j==right)])<=10:
            matches[j].add(k)
    if min(map(len,matches.values()))<3:return 0
    valid=[]
    for k,(l,r) in measured.items():
        if k not in reference:continue
        width=reference[k]/math.cos(heading)
        mid=CX+FX*math.tan(heading)+width*(y+.145*math.sin(heading))/LANE
        if (abs(r-l-width)<=.10*width and abs(.5*(r+l)-mid)<=.06*width
                and max(abs(l-mid+.5*width),abs(r-mid-.5*width))<=.10*width):
            valid.append(k)
    if len(valid)<7 or max(valid)-min(valid)<10 or len({int(k)//2 for k in valid})<5:return 0
    return len(valid)


class Align:
    """Stay under closed-loop lane control while confirming the new lane."""
    def __init__(self,turn,t,c):
        self.turn=turn
        self.start,self.x0=t,c.x
        self.last=t
        self.good=0
        self.both=t
        self.rows=[0]*3
        self.widths=scan_widths(turn.reference)
        self.debug={}
        self.last_frame=None
        self.status='awaiting first frame'
        c.base=30.
        c.mode='CENTER'
        c.locked=0
        print('ALIGN %s | X=%.3f | verify divider + new outer edge in motion'%(turn.name,c.x),flush=True)

    def guard(self,t,c):
        if t-self.both>.24 or c.x-self.x0>.48 or t-self.start>2.4:
            limit='pair gap' if t-self.both>.24 else ('distance' if c.x-self.x0>.48 else 'time')
            stop('target not centered %s | %s dx=%.3f dt=%.2f gap=%.2f stripes=%s good=%d offset=%+.1fcm yaw=%+.1f rate=%+.1f | %s'%
                 (self.turn.name,limit,c.x-self.x0,t-self.start,t-self.both,self.rows,self.good,
                  100*c.y,math.degrees(c.angle),c.rate,self.status))

    def frame(self,t,c,msg,pair,age):
        if t<=self.last:return False
        if t-self.last>.13:self.good=0
        self.last=t
        heading=c.angle-math.radians(c.rate)*max(0.,age)
        y=c.y+(1-self.turn.step)*LANE+.145*math.sin(heading)
        support=marks(msg,self.turn.reference,y,heading,with_rows=True,debug=self.debug)
        self.last_frame=msg
        self.rows=list(map(len,support))
        common=support[1] & support[2 if self.turn.step==0 else 0]
        common &= {k for k,_,_ in pair.points} if pair else set()
        direct=target_rows(support,self.turn.step,pair)
        verified=0 if direct else verify_alignment_pair(pair,self.widths,heading,c.y,
                                                        self.turn.step,self.debug['used'])
        both=direct or verified>0
        if both and 0<=age<=.12:self.both=t
        offset=pair.lateral(heading)-.145*math.sin(heading) if both else math.inf
        reasons=[]
        if not both:reasons.append('pair')
        if not 0<=age<=.12:reasons.append('age')
        if both and max(abs(c.y),abs(offset),abs(offset-c.y))>.012:reasons.append('offset')
        if abs(c.angle)>math.radians(2):reasons.append('yaw')
        if pair and max(abs(pair.angle),abs(pair.angle-heading))>math.radians(3):reasons.append('vision angle')
        if abs(c.rate)>6:reasons.append('rate')
        self.status='common=%d verified=%d %s'%(len(common),verified,','.join(reasons) or 'stable')
        ok=not reasons
        self.good=self.good+1 if ok else 0
        self.guard(t,c)
        if self.good<5 or c.x-self.x0<.08 or t-self.start<.30:
            c.mode='CENTER'
            c.locked=0
            return False
        c.mode='TRACK'
        c.locked=self.good
        print('LOCK %s | X=%.3f offset=%+.1fcm yaw=%+.1f rate=%+.1f | centered=%d stripes=%s'%
              (self.turn.name,c.x,offset*100,math.degrees(c.angle),c.rate,self.good,self.rows),flush=True)
        return True


class Switch:
    """Follow a smooth lateral shift, then verify the new lane on camera."""
    def __init__(self,t,c,step,pair,sonar,slow_entry=False):
        self.step=step
        self.side=1 if step==0 else -1
        self.x0,self.y0,self.start=c.x,c.y,t
        self.speed=30 if slow_entry else PROFILES[c.limit]
        self.reference={k:r-l for k,l,r in pair.points}
        self.peak=self.lock=self.third=0
        self.seen=t
        self.stripes=[0,0,0]
        self.debug={}
        self.last_frame=None
        self.widths=scan_widths(self.reference)
        self.errors=deque(maxlen=3)
        self.trim=0.
        self.reason='waiting for target'
        self.deadline=sonar-.20
        self.name='LEFT' if not step else 'RIGHT'
        print('CHANGE %s | X=%.3f sonar=%.3fm | PWM %d'%(self.name,c.x,sonar,self.speed),flush=True)

    def frame(self,t,c,msg,pair,age):
        # The camera is ahead of the axle. Permit its small shift while
        # turning, then require agreement with both edges of the target lane.
        a=c.angle-math.radians(c.rate)*max(0,age)
        y=c.y+self.step*LANE+.145*math.sin(a)
        support=marks(msg,self.reference,y,a,with_rows=True,debug=self.debug)
        self.last_frame=msg
        self.stripes=list(map(len,support))
        outer=support[2 if self.step==0 else 0]
        divider=support[1]
        if max(len(divider),len(outer))>=5:self.seen=t
        common=outer & divider
        both=len(common)>=5 and max(common)-min(common)>=4
        if both:self.third+=1
        dx=c.x-self.x0
        # Use the camera while there is still room to steer. Wait for a
        # real crossing, consistent recent observations and the new edge.
        measured=edge_position(self.debug['used'],self.widths,self.step,a)
        if (.35*LENGTH<dx<.94*LENGTH and self.peak>math.radians(10)
                and self.side*a>.13 and measured is not None and 0<=age<=.12):
            error=measured-c.y
            if abs(error)<=.080:
                self.errors.append((t,error))
                if len(self.errors)==3 and t-self.errors[0][0]<=.22:
                    values=[x for _,x in self.errors]
                    e=median(values)
                    if max(values)-min(values)<.022 and abs(e)>.006:
                        adjustment=clip(.32*e,.005)
                        if abs(self.trim+adjustment)<=.065:
                            c.y+=adjustment
                            self.trim+=adjustment
            else:self.errors.clear()
        else:self.errors.clear()
        if pair is None:
            self.reason='no straight fit'
            self.lock=0
            return False
        # Correct accumulated gyro drift once the divider AND the new
        # outside stripe agree with the projected pose. The camera origin
        # is 145 mm ahead of the axle in the supplied URDF.
        delta=pair.angle-a
        shift=c.y-self.side*LANE
        if (c.x-self.x0>.70*LENGTH and self.peak>=math.radians(10)
                and self.third>=2 and both and abs(shift)<.095
                and abs(a)<.22 and abs(delta)<.085):
            measured=pair.lateral(pair.angle)-.145*math.sin(pair.angle)
            if abs(measured-shift)<.055:
                correction=.28*clip(delta,.030)
                c.angle+=correction
                a+=correction
                c.y+=.28*clip(measured-shift,.020)
                shift=c.y-self.side*LANE
        offset=pair.lateral(a)-.145*math.sin(a)
        # The old pair must not correct the grid during a crossing.
        # Acquisition only hands off to low-speed centering. Full speed
        # still requires five fresh pairs at <=1.2 cm and <=2 degrees.
        checks=[('crossing',dx>=.87*LENGTH and self.peak>=math.radians(10)),
                ('common rows',self.third>=2 and target_rows(support,self.step,pair,entry=True)),
                ('odometry',abs(shift)<.050),('offset',abs(offset)<min(.034,c.room)),
                ('agreement',abs(shift-offset)<.038),
                ('heading',abs(a)<math.radians(5) and abs(pair.angle)<math.radians(5)),
                ('yaw agreement',abs(a-pair.angle)<math.radians(4)),('rate',abs(c.rate)<10)]
        missing=[name for name,passed in checks if not passed]
        self.reason='%s common=%d camera=%+.1fcm odom=%+.1fcm angle=%+.1f rate=%+.1f'%(
            ','.join(missing) or 'confirming',len(common),100*offset,100*shift,math.degrees(pair.angle),c.rate)
        ok=not missing
        if t-getattr(self,'last_candidate',t)>.14:self.lock=0
        self.last_candidate=t
        self.lock=self.lock+1 if ok else 0
        if self.lock<3:return False
        c.y=offset
        c.angle+=.25*(pair.angle-a)
        c.check_pose()
        c.sparse=False
        return True

    def guard(self,t,c):
        dx=c.x-self.x0
        if dx>min(self.deadline,LENGTH+.27) or t-self.start>10.:
            stop('target lane not confirmed | X=%.3f yaw=%+.1f stripes=%s lock=%d | %s'%
                 (c.x,math.degrees(c.angle),self.stripes,self.lock,self.reason))
        if abs(c.angle)>.56 or abs(c.rate)>48:stop('excess heading or turn rate')
        self.peak=max(self.peak,c.angle*self.side)
        if dx>.50 and self.peak<math.radians(7):stop('no steering response')

    def command(self,t,c):
        self.guard(t,c)
        dx=c.x-self.x0
        if t-self.seen>.23:
            stop('lost divider and target stripe in change | %s X=%.3f yaw=%+.1f raw=%s used=%s gap=%.3fs'%
                 (self.name,c.x,math.degrees(c.angle),self.debug.get('direct'),self.stripes,t-self.seen))
        q=min(1.,max(0.,dx/LENGTH))
        travel=self.side*LANE-self.y0
        wanted=self.y0+travel*q*q*(3-2*q)
        slope=travel*6*q*(1-q)/LENGTH
        k=travel*6*(1-2*q)/LENGTH**2/(1+slope*slope)**1.5 if q<1 else 0.
        err=wanted-c.y
        if abs(err)>.073:stop('departure from change path')
        # Check both outside edges, including projected motion.
        for val in (c.y,c.y+.15*math.sin(c.angle)):
            if not -c.room<self.side*val<LANE+c.room:
                stop('outside road clearance during change')
        aim=math.atan(slope+2.8*err)
        base=min(self.speed,34) if dx>=LENGTH else self.speed
        # Higher profiles retain the usual sonar entry and countersteer.
        # Raise only the middle of the arc, where curvature is lowest.
        if (self.speed==48 and c.limit in MID_BOOST and t-self.seen<=.10
                and abs(err)<.025 and abs(c.rate)<38 and abs(c.angle-aim)<.10):
            fraction=max(0.,min(1.,(q-.06)/.23,(.91-q)/.23))
            base+=round(MID_BOOST[c.limit]*fraction)
        # Differential drive, nominal 23 cm effective track. Curvature
        # feed-forward plus heading feedback and gyro damping.
        rate_ref=math.degrees(k*base*.0077)
        u=base*(.68*(c.angle-aim)-.115*k+c.trim/32)+.035*(c.rate-rate_ref)
        c.base=float(base)
        return pwm_pair(u,base,max(68,c.limit),turn=True)


class Course:
    def __init__(self,metres,offset=0.):
        self.step=0
        self.required=1 if metres==5 else 2
        self.turn=None
        self.align=None
        self.final_entry=None
        self.new_lane=False
        self.ranges=Ranges(offset)
        self.approach=None
        self.wait_since=None
        self.slow_entry=False
        self.returns=deque(maxlen=3)

    def begin_wait(self,t,c):
        if self.step>=self.required or self.turn or self.wait_since is not None:stop('invalid search phase')
        self.wait_since=t
        # We enter the left lane before x=4. Keep listening immediately,
        # but measure the same search budget from each segment marker.
        self.lead=max(0.,4.*self.step-c.x)
        self.search_origin=c.travel+self.lead
        self.returns.clear()
        print('WAIT FOR RANGE | obstacle %d | PWM <=32 nominal | by X=%.2fm'%(
            self.step+1,OBSTACLES[self.step]-ACQUIRE_BY),flush=True)

    def search_expired(self,t,c):
        return (c.x>=OBSTACLES[self.step]-ACQUIRE_BY or c.travel-self.search_origin>=2.50
                or t-self.wait_since>=12.+self.lead/.20)

    def fresh(self,t,c):
        if self.wait_since is None:return self.ranges.fresh(t)
        if t-self.ranges.last>.22:stop("sonar stream stale")
        if self.turn or self.search_expired(t,c):
            stop('no live distance confirmed during supervised approach')
        return False

    @property
    def lane(self):return self.step%2

    @property
    def phase(self):
        if self.turn:return 'CHANGE_'+self.turn.name
        if self.align:return 'ALIGN_'+self.align.turn.name
        if self.final_entry is not None:return 'TASK1_CENTER'
        return ('RIGHT','LEFT','FINAL_RIGHT')[self.step]

    def ping(self,t,d,c):
        self.ranges.ping(t,d,c.x,self.step,self.turn is not None)
        if self.new_lane and not self.turn and (d is None or math.isfinite(d)):
            self.new_lane=False
            if d is None:self.begin_wait(t,c)
        if self.wait_since is not None:
            if d is None or not math.isfinite(d):
                self.returns.clear()
            else:
                if abs(c.x+d+self.ranges.offset-OBSTACLES[self.step])>.60:
                    stop('unexpected obstacle during supervised approach')
                self.returns.append((t,c.x+d))
                if len(self.returns)==3:
                    positions=[v for _,v in self.returns]
                    if (t-self.returns[0][0]<=.38 and max(positions)-min(positions)<=.10
                            and not self.search_expired(t,c)):
                        self.slow_entry=d<1.91
                        self.wait_since=None
                        print('RANGE ACQUIRED | X=%.3f range=%.3fm'%(c.x,d),flush=True)
        if (not self.turn and self.step<self.required and d is not None and
                math.isfinite(d) and min(d,d+self.ranges.offset)<=TRACK_FROM):
            # This estimate can only reduce speed. A turn still needs
            # three fresh closing measurements in road coordinates.
            edge=c.x+min(d,d+self.ranges.offset)
            self.approach=min(edge,self.approach) if self.approach is not None else edge

    def cap(self,c):
        if self.final_entry is not None:return 30
        if self.align:return 30
        if self.wait_since is not None or self.slow_entry:return 32
        if self.approach is None:return c.limit
        turn=PROFILES[c.limit]
        f=max(0.,min(1.,(self.approach-c.x-1.68)/.36))
        return turn+(c.limit-turn)*f

    def check(self,t,c,pair,speed=0.):
        ready=self.fresh(t,c)
        if self.align:self.align.guard(t,c)
        if self.wait_since is not None or self.turn or self.step>=self.required:return
        # If the sensor is actively out of range, slow down before the
        # expected turn rather than entering a short change at cruise speed.
        edge=OBSTACLES[self.step]
        if c.x>=edge-2.35 and self.approach is None:
            self.slow_entry=True
        # A live reading can place the obstacle closer than its course
        # marker. Do not keep advancing on expired confirmation there.
        reached_turn=(self.approach is not None and self.approach-c.x<=TRIGGER
                      and math.isfinite(self.ranges.closing))
        if (c.x>=edge-ACQUIRE_BY or reached_turn) and t-self.ranges.closing>.32:
            stop('expected obstacle not confirmed by sonar, X=%.3f'%c.x)
        if c.x>=OBSTACLES[self.step]-LATEST:
            stop('expected obstacle not confirmed by sonar, X=%.3f'%c.x)
        if self.align or not ready or pair is None:return
        if (c.mode!='TRACK' or pair.sparse or abs(c.angle)>.07 or abs(c.y)>.02
                or abs(c.rate)>10 or len(pair.points)<9 or c.base<(30 if self.slow_entry else PROFILES[c.limit])):return
        if speed>.46:stop('too fast for short change')
        distance=min(self.ranges.value,self.ranges.value+self.ranges.offset,self.ranges.estimate)
        self.turn=Switch(t,c,self.step,pair,distance,self.slow_entry)
        self.ranges.hits.clear()
        self.ranges.ready=False
        self.ranges.closing=float('-inf')

    def crossed(self,t,c):
        if self.step==1:
            # Switch has already verified the divider and right boundary
            # on three fresh frames. Stay in the current odometry frame.
            self.final_entry=c.x
            c.mode='CENTER'
            c.base=30.
            c.locked=0
            print('ALIGN RIGHT | X=%.3f | TASK1 CENTER -> TRACK | target 10 m'%c.x,flush=True)
        else:
            self.align=Align(self.turn,t,c)
        self.step+=1
        self.new_lane=self.step<self.required
        self.slow_entry=False
        self.turn=None
        self.approach=None
        self.ranges.hits.clear()
        self.ranges.ready=False
        self.ranges.closing=float('-inf')
        self.ranges.estimate=None
        self.returns.clear()

    def final_frame(self,c,pair,age):
        # The straight controller has just fused this frame with the gyro.
        # Do not require a second crossing-mask match on the straight.
        if self.final_entry is None:return
        # The straight controller tracks the camera. At the handoff check
        # the axle too, especially when lateral travel lagged the estimate.
        axle=c.y-.145*math.sin(c.angle)
        if (c.mode=='TRACK' and c.locked>=4 and c.x-self.final_entry>=.08
                and abs(axle)<=.012
                and not pair.sparse and 0<=age<=.12 and abs(c.rate)<=6
                and abs(c.angle)<math.radians(2) and abs(c.y)<=.012
                and abs(pair.angle-c.angle)<=math.radians(3)):
            self.final_entry=None
            print('LOCK RIGHT | X=%.3f offset=%+.1fcm yaw=%+.1f | TASK1 TRACK'%(
                c.x,c.y*100,math.degrees(c.angle)),flush=True)

    def complete(self):
        if self.step!=self.required or self.turn or self.align or self.final_entry is not None:
            stop('incomplete obstacle sequence')

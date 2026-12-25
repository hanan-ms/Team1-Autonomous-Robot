"""Straight paired tape. Optical axis on chassis center, no stored lane profile."""
from dataclasses import dataclass
import math
from statistics import median
import numpy as np
import hardware as hw
from observer import Filter


# The lane midpoint is measured in the image. 512 px is an approximate
# horizontal focal length for estimating a small heading, not an intrinsic fit.
CX = 319.5
FX = 512.
LANE = .40


@dataclass(frozen=True)
class Pair:
    left: float
    right: float
    angle: float
    points: tuple

    @property
    def bands(self):
        return len({int(y)//2 for y,_,_ in self.points})

    @property
    def sparse(self):
        return len(self.points)<9 or self.bands==5

    @property
    def width(self):
        return self.right-self.left

    @property
    def shift(self):
        return (self.left+self.right)*.5-CX

    def lateral(self, heading):
        # Positive when the car is to the left. Remove heading from the
        # offset at the current image depth before converting to metres.
        return (self.shift-FX*math.tan(heading))*LANE/self.width


def faint(profile,hits,masks=None,y=None):
    # Recover a faint strip only with brighter floor on both sides. A
    # contradictory strong detection cannot be replaced by this pass.
    mask=profile<min(140,.74*np.percentile(profile,75))
    edges=np.flatnonzero(np.diff(np.r_[False,mask,False]))
    result=[]
    for a,b in edges.reshape(-1,2):
        if 8<=b-a<=42 and 12<=a and b<=628:
            floor=min(profile[a-12:a-3].mean(),profile[b+3:b+12].mean())
            if profile[a:b].mean()<=min(floor-35,.70*floor):
                result.append((a+b)/1280)
    if len(result)==2 and all(any(abs(x-h)<.012 for h in result) for x in hits):
        if masks is not None:masks[y]=mask
        return result
    return hits


def primary_rows(msg,masks=None):
    if (msg.width,msg.height)!=(640,480):
        hw.stop('expected 640x480')
    # Disjoint three-pixel slices. Always refit both measured strips.
    rows=[]
    profiles={}
    for y, hits in hw.rows(msg, masks=masks, levels=range(52,91), profiles=profiles, narrow=True):
        if len(hits)<2:
            hits=faint(profiles[y],hits,masks,y)
        candidates=[(a*640-.5,b*640-.5) for a,b in zip(hits,hits[1:])
                    if .015<a<.5<b<.985 and .26<b-a<.95]
        if len(candidates)==1:
            rows.append((y,*candidates[0]))
    return rows


def local_rows(msg,masks=None):
    """Test each strip against its own two shoulders on the current frame."""
    # Trim one bright and one dark pixel in each five-high sample. This also
    # prevents a single shared pixel row from supplying a second hit.
    n={'mono8':1,'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4}[msg.encoding]
    im=np.frombuffer(msg.data,np.uint8).reshape(480,msg.step)[:,:640*n].reshape(480,640,n)
    levels=np.arange(52,91)
    k=levels[:,None]*480//100+np.arange(5)
    gray=im[k,:,:3].mean(axis=3,dtype=np.float32)
    v=(gray.sum(axis=1)-gray.max(axis=1)-gray.min(axis=1))/3
    # The smaller of the two flanks resists a bright reflection.
    sums=np.cumsum(np.pad(v,((0,0),(1,0))),axis=1)
    avg=(sums[:,7:]-sums[:,:-7])/7
    side=22
    floor=np.minimum(avg[:,:-2*side],avg[:,2*side:])
    contrast=floor-avg[:,side:-side]
    dark=contrast>=np.maximum(16.,.15*floor)
    if masks is not None:
        masks.update(zip(levels,np.pad(dark,((0,0),(side+3,side+3)))))
    # Never join clipped marks to the edge of the picture.
    rows=[]
    ambiguous=0
    for y,mask,response in zip(levels,dark,contrast):
        edges=np.flatnonzero(np.diff(np.r_[False,mask,False]))
        marks=[]
        for a,b in edges.reshape(-1,2):
            if not (0<a<b<len(mask) and 7<=b-a<=42):continue
            # Width at half contrast avoids inflating very dark cracks.
            band=response[a:b]
            width=np.count_nonzero(band>=.5*band.max())
            if width>=7:marks.append(((a+b-1)*.5+side+3,width))
        if len(marks)<2:continue
        if len(marks)>8:
            ambiguous+=1
            continue
        # A skinny tile joint between the tapes should not split a pair.
        # Never select between multiple plausible lanes or include an
        # intermediate stripe comparable in thickness to the boundaries.
        choices=[]
        for a,wa in marks:
            if a>=CX:break
            for b,wb in marks:
                if not CX<b or not .26*640<b-a<.95*640:continue
                if min(wa,wb)<.55*max(wa,wb):continue
                if any(a<x<b and w>=.60*min(wa,wb) for x,w in marks):continue
                choices.append((a,b))
        if len(choices)==1:
            rows.append((int(y),*choices[0]))
        elif len(choices)>1:
            ambiguous+=1
    return rows,ambiguous


def fit(rows,*,min_span=12):
    """Apply identical geometric requirements to either extraction method."""
    if len(rows)<5:
        return None,'few_rows=%d'%len(rows)
    p=np.asarray(rows)
    y=p[:,0]
    # Median of well-separated edge slopes rejects a few seams/noisy rows.
    i,j=np.nonzero(y[:,None]-y[None,:]>=6)
    if not len(i):
        return None,'short_span'
    slope=np.median((p[i,1:]-p[j,1:])/(y[i]-y[j])[:,None],axis=0)
    intercepts=p[:,1:]-y[:,None]*slope
    keep=np.max(abs(intercepts-np.median(intercepts,axis=0)),axis=1)<=6.
    p=p[keep]
    if len(p)<max(5,.68*len(rows)):
        return None,'fit=%d/%d'%(len(p),len(rows))
    if np.ptp(p[:,0])<min_span:
        return None,'span=%.0f%%'%np.ptp(p[:,0])
    # A pair in each 2%-high band counts once. The visible span comes
    # from the two extreme inliers, never a stored reference.
    bands={int(y)//2 for y in p[:,0]}
    available=max(bands)-min(bands)+1
    if len(bands)<5 or 2*len(bands)<=available:
        return None,'coverage=%d/%d'%(len(bands),available)
    dy=p[:,0]-np.mean(p[:,0])
    dl,dr=dy@p[:,1:]/(dy@dy)
    left,right=np.mean(p[:,1:],axis=0)
    # A nearly vertical floor joint paired with one angled tape can mimic
    # a valid width. Both boundaries must contribute to perspective.
    if not (4.5<dr-dl<18 and min(-dl,dr)>.22*(dr-dl) and 260<right-left<560):
        return None,'geometry(width=%.0f slopes=%.1f,%.1f)'%(right-left,dl,dr)
    if len(p)<9 or len(bands)==5:
        residual=p[:,1:]-[left,right]-dy[:,None]*[dl,dr]
        if np.max(np.abs(residual))>3.:
            return None,'sparse_scatter'
    # Midpoint relative to image axis = lateral/lane * apparent width
    # + heading intercept. Downward pitch changes which rows are visible.
    slope_mid=.5*(dl+dr)/(dr-dl)
    intercept=(left+right)*.5-CX-slope_mid*(right-left)
    return Pair(float(left),float(right),math.atan(intercept/FX),
                tuple(row for row,ok in zip(rows,keep) if ok)), '%drows-%d/%dbands'%(len(p),len(bands),available)


def detect(msg,info=None,masks=None):
    """No carry-over. Fit both boundaries anew, even on a retry."""
    if info is None:info={}
    info.clear()
    if masks is not None:
        masks.clear()
        masks.update(primary={},local={})
    rows=primary_rows(msg,masks['primary'] if masks is not None else None)
    p,why=fit(rows)
    info.update(primary=why,source='primary',rows=rows)
    if p is None or p.sparse:
        extra,ambiguous=local_rows(msg,masks['local'] if masks is not None else None)
        second,why=fit(extra)
        if ambiguous:why+=' ambiguous=%d'%ambiguous
        info.update(local=why,secondary=extra)
        if second and p:
            if (abs(second.angle-p.angle)>.05 or
                abs(second.lateral(p.angle)-p.lateral(p.angle))>.012):
                info.update(source='rejected',reason='scans_disagree')
                return None
        if second and (not p or len(second.points)>len(p.points)):
            info['source']='local'
            p=second
        if not p:info['source']='rejected'
        elif p.sparse:info['source']+='-sparse'
    elif masks is not None:
        # Preview comparison only. It must never change a primary decision.
        local_rows(msg,masks['local'])
    return p


def detail(info):
    return ' '.join(key+'='+info[key] for key in ('primary','local','reason') if key in info)


class LaneGrid(Filter):
    """Markov prediction from wheels and fused heading; current image scale."""
    def camera(self,t,l,r,lane):
        if lane not in (0,1) or not (0<=l<r<640 and 260<r-l<560) or t<=self.cam:
            return
        if self.t and abs(t-self.t)>.2:
            return
        w=r-l
        mids=CX+FX*math.tan(self.a)+w*(self.y-lane*LANE)/LANE
        self.lane_left_prediction=mids-w/2
        self.lane_right_prediction=mids+w/2
        self.update(self,l,r,sigma_px=20.)
        self.cam=t
        self.count+=1


def clip(x,limit):
    return max(-limit,min(limit,x))


def initial(samples):
    """Start from live lane direction, including when already off center."""
    angle=median(p.angle for p in samples)
    offsets=[p.lateral(angle) for p in samples]
    if max(offsets)-min(offsets)>.018 or max(abs(p.angle-angle) for p in samples)>.065:
        hw.stop('unstable lane measurement, keep car still')
    return angle,median(offsets)


FAST_RAMP = 72.
STRAIGHT_RAMP = 48.  # PWM per second, only on a confirmed straight at PWM 80


class Center:
    def __init__(self,angle,offset,body_cm,pwm):
        # Assume the smallest expected 38 cm gap and reserve a margin.
        self.room=min(.070,(.38-body_cm/100)/2-.015)
        self.angle=angle
        self.y=offset
        self.rate=self.travel=self.x=self.trim=0.
        self.limit=pwm
        self.base=30.
        self.mode='CENTER'
        self.locked=0
        self.sparse=False
        self.sparse_limit=38.
        self.check_pose()

    def check_pose(self):
        # Include the outward component over the next 15 cm of travel.
        projected=self.y+.15*math.sin(self.angle)
        if not math.isfinite(self.y+self.angle) or max(abs(self.y),abs(projected))>=self.room:
            hw.stop('lane edge or insufficient clearance for correction')
        if abs(self.angle)>math.radians(12):
            hw.stop('heading too far from straight lane')

    def predict(self,dt,left,right,gyro):
        if not math.isfinite(gyro) or abs(gyro)>125:
            hw.stop('excess rotation')
        self.rate+=.35*(gyro-self.rate)
        self.angle+=math.radians(gyro)*dt
        ds=(left+right)/2-self.travel
        self.travel+=ds
        self.x+=ds*math.cos(self.angle)
        self.y+=ds*math.sin(self.angle)

    def observe(self,p,age,*,align=False):
        # Correct IMU drift with a new visual angle. Account for a short
        # exposure-to-delivery delay when the chassis is already turning.
        turn=math.radians(self.rate)*max(0,age)
        self.sparse=p.sparse
        self.sparse_limit=30. if p.bands==5 else 38.
        if self.sparse and abs(p.angle+turn-self.angle)>.08:
            hw.stop('sparse pair conflicts with IMU heading')
        self.angle+=.16*clip(p.angle+turn-self.angle,.075)
        position=p.lateral(self.angle-turn)
        if align:position-=.145*math.sin(self.angle-turn)
        if not math.isfinite(position) or abs(position)>=self.room or abs(position-self.y)>.04:
            hw.stop('lane edge or inconsistent midpoint')
        self.y+=.40*(position-self.y)
        self.check_pose()
        if abs(self.y)<.014 and abs(self.angle)<.045:
            self.locked+=1
            if self.locked>=4:
                self.mode='TRACK'
        else:
            self.locked=0
            if abs(self.y)>.025 or abs(self.angle)>.075:
                self.mode='CENTER'

    def ramp_rate(self,markov,cap):
        if (self.limit in (80,85,90) and cap==self.limit and self.mode=='TRACK' and self.locked>=4
                and not self.sparse and markov is not None and abs(markov-self.y)<=.012
                and abs(self.y)<=.012 and abs(self.angle)<=math.radians(2)
                and abs(self.rate)<=6):
            return FAST_RAMP if self.limit>80 else STRAIGHT_RAMP
        return 24.

    def command(self,dt,remaining,markov,slow=False,*,taper=True,hold=False,cap=None,align=False):
        self.check_pose()
        if remaining<=0:
            return None
        # Markov follows the same camera. Limit its influence and never
        # substitute it for a lost boundary.
        y=self.y
        if markov is not None:
            y+=.20*clip(markov-y,.015)
        if self.mode=='CENTER' or slow:
            self.base=30.
        elif not hold:
            self.base=min(self.limit,self.base+self.ramp_rate(markov,cap)*dt)
        if self.sparse:
            self.base=min(self.base,self.sparse_limit)
        if cap is not None:
            self.base=min(self.base,cap)
        base=int(self.base)
        if taper:
            base=min(base,30+int(max(0.,remaining-.12)*32))
        # Aim back towards center, then straighten. The gyro damps rotation.
        target=-clip((4.2 if align else 2.8)*y,.115)
        # Near the midpoint avoid commanding a residual turn to chase
        # millimetres of lateral noise. Keep the same mean motor speed.
        near=align and abs(y)<.012
        if near:target*=abs(y)/.012
        if not hold and self.mode=='TRACK' and abs(self.rate)<9:
            self.trim=clip(self.trim+18*y*dt,1.25)
        u=((38 if near else 26)*(self.angle-target)+self.trim)*base/32+.055*self.rate
        return hw.pwm_pair(u,base,max(68,self.limit))

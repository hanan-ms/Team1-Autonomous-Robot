"""Straight paired tape. Optical axis on chassis center, no stored lane profile."""
from dataclasses import dataclass
import math
from statistics import median
import numpy as np
import hardware as hw
import edges
from observer import Filter


# The lane midpoint is measured in the image. 512 px is an approximate
# horizontal focal length for estimating a small heading, not an intrinsic fit.
CX = 319.5
FX = 512.
LANE = .40
MIN_RECOVERY_ROWS = 10
REFERENCE_ROWS = 27
MAX_AMBIGUOUS_ROWS = 2


@dataclass(frozen=True)
class Pair:
    left: float
    right: float
    angle: float
    points: tuple
    recovered: bool = False

    @property
    def bands(self):
        return len({int(y)//2 for y,_,_ in self.points})

    @property
    def sparse(self):
        return self.recovered or len(self.points)<9 or self.bands==5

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


def faint(profile,hits,bright,masks=None,y=None):
    # Recover a faint strip only with brighter floor on both sides. A
    # contradictory strong detection cannot be replaced by this pass.
    mask=profile<min(140,.74*bright)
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


def primary_rows(msg,masks=None,profiles=None):
    if (msg.width,msg.height)!=(640,480):
        hw.stop('expected 640x480')
    # Disjoint three-pixel slices. Always refit both measured strips.
    rows=[]
    if profiles is None:profiles={}
    levels={}
    for y, hits in hw.rows(msg, masks=masks, levels=range(52,91), profiles=profiles,
                           narrow=True,brightness=levels):
        if len(hits)<2:
            hits=faint(profiles[y],hits,levels[y],masks,y)
        candidates=[(a*640-.5,b*640-.5) for a,b in zip(hits,hits[1:])
                    if .015<a<.5<b<.985 and .26<b-a<.95]
        if len(candidates)==1:
            rows.append((y,*candidates[0]))
    return rows


def local_rows(msg,masks=None,*,glare=False,cache=None):
    """Test each strip against its own two shoulders on the current frame."""
    # Trim one bright and one dark pixel in each five-high sample. This also
    # prevents a single shared pixel row from supplying a second hit.
    n={'mono8':1,'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4}[msg.encoding]
    im=np.frombuffer(msg.data,np.uint8).reshape(480,msg.step)[:,:640*n].reshape(480,640,n)
    levels=np.arange(52,91)
    k=levels[:,None]*480//100+np.arange(5)
    if cache is not None and 'trim' in cache:
        v=cache['trim']
    else:
        gray=im[k,:,:3].mean(axis=3,dtype=np.float32)
        dark=gray.min(axis=1)
        total=gray.sum(axis=1)
        v=(total-gray.max(axis=1)-dark)/3
        if cache is not None:
            # Dust and reflections brighten a few pixels on dark tape.
            # Keep some mean intensity to suppress isolated dark specks.
            # Percentages sometimes start four pixels apart. Exclude a
            # shared boundary from BOTH minima, so one real dark scanline
            # can never vote twice.
            shared=np.flatnonzero(k[:-1,-1]==k[1:,0])
            gray[shared,-1]=gray[shared,-2]
            gray[shared+1,0]=gray[shared+1,1]
            cache.update(trim=v,shadow=.75*gray.min(axis=1)+.05*gray.sum(axis=1))
    if glare:
        # Limit the influence of specular highlights on nearby floor estimates.
        v=np.minimum(v,225.)
    # The smaller of the two flanks resists a bright reflection.
    sums=np.cumsum(np.pad(v,((0,0),(1,0))),axis=1)
    avg=(sums[:,7:]-sums[:,:-7])/7
    side=16 if glare else 22
    floor=np.minimum(avg[:,:-2*side],avg[:,2*side:])
    contrast=floor-avg[:,side:-side]
    dark=contrast>=(np.maximum(13.,.18*floor) if glare else np.maximum(16.,.15*floor))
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


def median_model(p,i,j):
    slope=np.median((p[i,1:]-p[j,1:])/(p[i,0]-p[j,0])[:,None],axis=0)
    return slope,np.median(p[:,1:]-p[:,0,None]*slope,axis=0)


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
    slope,offset=median_model(p,i,j)
    keep=np.max(abs(p[:,1:]-y[:,None]*slope-offset),axis=1)<=6.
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


def consensus(rows):
    """Find a joint two-edge fit among glare, tile seams and broken stripes."""
    n=len(rows)
    if n<MIN_RECOVERY_ROWS:
        return None
    a=np.asarray(rows,dtype=float)
    y=a[:,0]
    if len(np.unique(y))!=n:
        return None
    # Include the exact scan model that produced the logged fit count.
    # Refitting only from endpoints can otherwise lose a borderline row.
    i,j=np.nonzero(y[:,None]-y[None,:]>=12)
    if not len(i):
        return None
    slopes=(a[i,1:]-a[j,1:])/(y[i]-y[j])[:,None]
    offsets=a[i,1:]-y[i,None]*slopes
    slope,offset=median_model(a,*np.nonzero(y[:,None]-y[None,:]>=6))
    slopes=np.vstack((slopes,slope))
    offsets=np.vstack((offsets,offset))
    width=slopes[:,1]-slopes[:,0]
    ok=((width>4.5)&(width<18)&(np.minimum(-slopes[:,0],slopes[:,1])>.22*width))
    if not ok.any():
        return None
    slopes=slopes[ok]
    offsets=offsets[ok]
    error=np.max(np.abs(offsets[:,None,:]+slopes[:,None,:]*y[None,:,None]-a[:,1:]),axis=2)
    keep=error<=6.
    minimum=max(MIN_RECOVERY_ROWS,math.ceil(MIN_RECOVERY_ROWS*n/REFERENCE_ROWS))
    supported=keep.sum(axis=1)>=minimum
    if not supported.any():
        return None
    score=(keep*(1.-.04*error)).sum(axis=1)
    best=np.where(supported,score,-1.).argmax()
    # A second similarly supported lane at either end is ambiguous.
    for level in (72.,87.):
        predicted=offsets+slopes*level
        different=np.max(abs(predicted-predicted[best]),axis=1)>22
        if np.any(different & (score>=.85*score[best])):
            return None
    subset=[row for row,k in zip(rows,keep[best]) if k]
    pair,_=fit(subset)
    if pair is None or len(pair.points)<minimum or pair.bands<6:
        return None
    return Pair(pair.left,pair.right,pair.angle,pair.points,True)


def recover(msg,info,ambiguous,cache=None):
    # local_rows already discards each ambiguous row. Never count these
    # rows as evidence, or pool votes across scans of the same image.
    if ambiguous>MAX_AMBIGUOUS_ROWS:
        info['reason']='too_many_ambiguous_rows'
        return None
    scans=[('primary',info['rows']),('local',info['secondary'])]
    adaptive,uncertain=local_rows(msg,glare=True,cache=cache)
    if uncertain<=MAX_AMBIGUOUS_ROWS:
        scans.append(('adaptive',adaptive))
    found=[(p,len(rows),name) for name,rows in scans if (p:=consensus(rows))]
    if not found:
        return None
    p,n,name=max(found,key=lambda entry:len(entry[0].points))
    if any(abs(other.angle-p.angle)>.05 or
           abs(other.lateral(p.angle)-p.lateral(p.angle))>.012 for other,_,_ in found):
        info['reason']='glare_disagreement'
        return None
    info.update(source='glare',glare='%d/%d'%(len(p.points),n),accepted_scan=name)
    return p


def edge_pair(profiles,info,prior,cache):
    """Use the current grayscale samples only. Short tips cannot steer."""
    if not profiles or info.get('reason') or 'shadow' not in cache:
        return prior
    support=[]
    rows=edges.paired(cache['shadow'],support)
    if not prior and len(rows)<10 and not edges.staggered(support,rows):
        expanded=[]
        extra=edges.paired(cache['shadow'],expanded,perspective=True)
        if (len(extra)>=5 and (len(extra)>=10 or edges.staggered(expanded,extra))
                and len(expanded)==2 and all(
                sum(w>=9 for x,w,s in side.values())>=7 for side in expanded)):
            rows,support=extra,expanded
    if len(rows)<5:
        return prior
    span=rows[-1][0]-rows[0][0]
    bands={y//2 for y,_,_ in rows}
    if (len(rows)<12 or span<12 or len(bands)<7
            or 2*len(bands)<=max(bands)-min(bands)+1):
        result=edges.staggered(support,rows)
        if result is not None and not prior:
            left,right,dl,dr=result
            intercept=(left+right)*.5-CX-.5*(dl+dr)*(right-left)/(dr-dl)
            info.update(source='edge',extended_edges=True,edge='L%d-R%d-common%d'%(
                len(support[0]),len(support[1]),len(rows)))
            return Pair(float(left),float(right),math.atan(intercept/FX),tuple(rows))
    if 7<=span<12 and rows[0][0]>=75 and rows[-1][0]>=86:
        tip,_=fit(rows,min_span=7)
        if tip and len(tip.points)>=7:
            info['edge_rows']=tip.points
        return prior
    if len(rows)<MIN_RECOVERY_ROWS:
        return prior
    p,_=fit(rows)
    if not p or len(p.points)<MIN_RECOVERY_ROWS or p.bands<6:
        return prior
    if prior and (abs(prior.angle-p.angle)>.05 or
                  abs(prior.lateral(p.angle)-p.lateral(p.angle))>.012):
        info.update(source='rejected',reason='edge_disagreement')
        return None
    # A small segment needs the existing reduced-speed IMU guard. Only
    # extended, low-scatter pairs qualify for the seven-frame start check.
    a=np.asarray(p.points)
    dy=a[:,0]-a[:,0].mean()
    err=a[:,1:]-a[:,1:].mean(axis=0)-dy[:,None]*((dy@a[:,1:])/(dy@dy))
    weak=(len(a)<12 or p.bands<7 or np.ptp(a[:,0])<12 or
          np.sqrt(np.mean(err**2))>1.8)
    if prior and weak:
        return prior
    info.update(source='edge',edge='%drows-%dbands'%(len(a),p.bands))
    return Pair(p.left,p.right,p.angle,p.points,weak)


def check_short_tips(info,cache):
    """A second measurement of two visible ends. Never supplies steering."""
    if (info.get('reason') or 'shadow' not in cache
            or len(info['rows'])<7 or 'ambiguous=' in info.get('local','')):
        return
    # Ignore at most one isolated far-field reflection per detector.
    # Any additional near-field measurement must be handled by the
    # ordinary two-scan checks and may not be replaced by this path.
    near_rows=[row for row in info['rows'] if row[0]>=75]
    other=info.get('secondary',[])
    if (len(info['rows'])-len(near_rows)>1 or len(other)>1
            or any(y>=75 for y,_,_ in other)):
        return
    brief,_=fit(near_rows,min_span=7)
    if not brief or len(near_rows)-len(brief.points)>1:
        return
    first,last=brief.points[0][0],brief.points[-1][0]
    if first<75 or last<86 or not 7<=last-first<12:
        return
    # Restrict the cross-check to the near field only after a short
    # primary pair. Never trim a long accepted lane into a short one.
    near=edges.paired(cache['shadow'][75-52:],top=75)
    if len(near)<7 or abs(first-near[0][0])>2 or abs(last-near[-1][0])>1:
        return
    measured={y:(l,r) for y,l,r in brief.points}
    common=[]
    for y,l,r in near:
        if y not in measured:continue
        a,b=measured[y]
        if max(abs(a-l),abs(b-r))>9 or abs((a+b-l-r)*.5)>3:
            return
        common.append((y,l,r))
    if len(common)>=7 and common[-1][0]-common[0][0]>=7:
        info['tip_check']=common
        info['tip_primary']=brief.points


def detect(msg,info=None,masks=None):
    """No carry-over. Fit both boundaries anew, even on a retry."""
    if info is None:info={}
    info.clear()
    if masks is not None:
        masks.clear()
        masks.update(primary={},local={})
    profiles={}
    rows=primary_rows(msg,masks['primary'] if masks is not None else None,profiles)
    p,why=fit(rows)
    info.update(primary=why,source='primary',rows=rows)
    cache={}
    if p is None or p.sparse:
        extra,ambiguous=local_rows(msg,masks['local'] if masks is not None else None,cache=cache)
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
        if not p:
            info['source']='rejected'
            p=recover(msg,info,ambiguous,cache)
            p=edge_pair(profiles,info,p,cache)
            if not p:check_short_tips(info,cache)
        elif p.sparse:
            info['source']+='-sparse'
            p=edge_pair(profiles,info,p,cache)
    elif masks is not None:
        # Preview comparison only. It must never change a primary decision.
        local_rows(msg,masks['local'])
    # With no fitted pair, a continuous near-centre stripe must not be
    # misclassified as empty floor during the inertial finish. Exclude the
    # distant rows so a stripe in the adjacent lane is still permitted.
    if profiles and (edges.central_stripe(list(profiles.values()),p,info) if p
                     else edges.central_stripe(list(profiles.values())[-19:])):
        info.update(source='rejected',reason='third_stripe')
        return None
    return p


def detail(info):
    return ' '.join(key+'='+info[key] for key in ('primary','local','glare','accepted_scan','edge','reason') if key in info)


class LaneGrid(Filter):
    """Markov prediction from wheels and fused heading; current image scale."""
    def camera(self,t,l,r,lane):
        if lane or not (0<=l<r<640 and 260<r-l<560) or t<=self.cam:
            return
        if self.t and abs(t-self.t)>.2:
            return
        w=r-l
        mids=CX+FX*math.tan(self.a)+w*self.y/LANE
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

    def observe(self,p,age):
        # Correct IMU drift with a new visual angle. Account for a short
        # exposure-to-delivery delay when the chassis is already turning.
        turn=math.radians(self.rate)*max(0,age)
        self.sparse=p.sparse
        self.sparse_limit=30. if p.bands==5 else 38.
        if self.sparse and abs(p.angle+turn-self.angle)>.08:
            hw.stop('sparse pair conflicts with IMU heading')
        self.angle+=.16*clip(p.angle+turn-self.angle,.075)
        position=p.lateral(self.angle-turn)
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

    def command(self,dt,remaining,markov,slow=False,*,taper=True,hold=False,boost=False,
                align_tail=False):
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
            # Increase only the slew rate on a well-observed straight.
            # Keep the starting PWM, wheel saturation and steering authority.
            fast=(boost and self.limit>=90 and self.locked>=4 and not self.sparse
                  and markov is not None and abs(markov-self.y)<.01
                  and abs(self.y)<.01 and abs(self.angle)<.035 and abs(self.rate)<9)
            rise=36*min(dt,.025) if fast else 24*dt
            self.base=min(self.limit,self.base+rise)
        if self.sparse:
            self.base=min(self.base,self.sparse_limit)
        base=int(self.base)
        if taper:
            base=min(base,30+int(max(0.,remaining-.12)*32))
        # Aim back towards center, then straighten. The gyro damps rotation.
        target=-clip(2.8*y,.115)
        if align_tail and target*self.angle>0:
            # The car is already pointing back toward the centre. Remove
            # excess yaw before both strips pass out of the field of view.
            target=0.
        if not hold and self.mode=='TRACK' and abs(self.rate)<9:
            self.trim=clip(self.trim+18*y*dt,1.25)
        u=(26*(self.angle-target)+self.trim)*base/32+.055*self.rate
        return hw.pwm_pair(u,base,ceiling=max(68,self.limit))

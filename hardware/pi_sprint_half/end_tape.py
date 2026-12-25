"""Bounded finish on a straight course, using recent poses and live sensors."""
from collections import deque
import math
import numpy as np
from center import fit, CX, FX, LANE
from hardware import stop, SPEED_STEPS


TARGET = 10.
WINDOW = 1.
FINAL_HALF = TARGET - .50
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
        self.half=False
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
        self.bottom_at=None
        self.history_match=False
        self.motion_only=False
        # Five consecutive full observations, including the approach to 9 m.
        # A sparse measurement or a time gap resets this buffer.
        self.approach=deque(maxlen=5)
        self.approach_status=deque(maxlen=5)
        self.last_reset='initial'
        self.aligning=False
        self.last_visible=None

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
            self.bottom_at=None
            if abs(pair.angle-state.angle)>.075:
                stop('end tape: new heading conflicts with IMU')
            if self.aligning and not pair.sparse:
                self.last_visible=t
            return
        # Keep visual evidence separate from permission to enter the finish.
        # A transient pose excursion does not invalidate the measured pixels.
        reset=None
        if state.x<TARGET-WINDOW-.4:
            reset='before-window'
        elif pair.sparse:
            reset='weak-pair'
        elif self.approach and not 0<t-self.approach[-1][0]<=.15:
            reset='frame-gap'
        if reset:
            self.last_reset=reset
            self.approach.clear()
            self.approach_status.clear()
        if reset in (None,'frame-gap'):
            status=self.pose_issue(state)
            self.approach.append((t,pair,state.angle,state.y,speed))
            self.approach_status.append(status or 'ok')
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
        # Glare may have obscured different rows in the last full image.
        # Restore only missing levels corroborated in three recent frames.
        # Express them at the reference pose, never as a fresh measurement.
        if (len(self.history)>=5 and self.reference and
                any(len(scan)>=5 and any(y not in self.reference for y,_,_ in scan)
                    for scan in scans)):
            recent=list(self.history)[-5:]
            t,_,angle,y0=recent[-1]
            evidence={}
            for when,p,a,lat in recent:
                if p.sparse or not 0<=t-when<=.5:
                    continue
                for y,l,r in p.points:
                    if y in self.reference or y<75:
                        continue
                    shift=FX*(math.tan(angle)-math.tan(a))+(r-l)*(y0-lat)/LANE
                    if abs(shift)<=18:
                        evidence.setdefault(y,[]).append((l+shift,r+shift))
            for y,values in evidence.items():
                if len(values)>=3 and np.max(np.ptp(values,axis=0))<=10:
                    self.reference[y]=tuple(np.median(values,axis=0))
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

    def bottom_support(self,t,state,info):
        """Check a short remnant only after handoff. Never derive steering from it."""
        if (not self.active or not 0<TARGET-state.x<=.35 or self.aligning
                or self.pose_issue(state) or state.sparse or len(self.history)<5
                or not 0<t-self.start[0]<=.50 or not 0<t-self.history[-1][0]<=.60):
            return False
        remaining=TARGET-state.x
        if (abs(state.angle)>math.radians(3.5)
                or max(abs(state.y),abs(state.y+max(.15,remaining)*math.sin(state.angle)))>=state.room-.019):
            return False
        # Far reflections and objects beside the lane can produce many
        # unrelated candidates. A second plausible lane still vetoes motion.
        scans=[]
        for key in ('rows','secondary'):
            points=info.get(key,())
            upper=[p for p in points if p[0]<85]
            if fit(upper,min_span=8)[0] is not None:
                return False
            scans.append({y:(l,r) for y,l,r in points})
        a,b=scans
        common=a.keys() & b.keys()
        near=sorted(y for y in a.keys() | b.keys() if 85<=y<=90)
        # After seeing the tips, the final few rows can disappear altogether.
        # This grace period can never be extended by another partial image.
        fading=(self.bottom_at is not None and 0<t-self.bottom_at<=.38
                and remaining<=.26 and len(near)<5)
        if not fading and (len(near)<5 or len(common.intersection(near))<2):
            return False
        # Check every bottom-row candidate. Use distinct heights once,
        # including rows on which just one detector still sees both edges.
        recent=list(self.history)[-5:]
        projected={}
        for when,p,angle,lat in recent:
            if p.sparse or not 0<t-when<=.9:
                continue
            yaw=FX*(math.tan(state.angle)-math.tan(angle))
            for y,l,r in p.points:
                shift=yaw+(r-l)*(state.y-lat)/LANE
                if y>=75 and abs(shift)<=20:
                    projected.setdefault(y,[]).append((l+shift,r+shift))
        edges=[]
        errors=[]
        for y in near:
            prior=projected.get(y,[])
            if len(prior)<3 or np.max(np.ptp(prior,axis=0))>18:
                return False
            samples=[s[y] for s in scans if y in s]
            if np.max(np.ptp(samples,axis=0))>5:
                return False
            residual=samples-np.median(prior,axis=0)
            if np.max(np.abs(residual))>18 or np.max(np.abs(np.diff(residual,axis=1)))>14:
                return False
            edges.append(np.mean(samples,axis=0))
            errors.append(np.max(np.abs(residual)))
        # A coherent opposing pair above the tips is not isolated clutter.
        for y in common:
            if 75<=y<85 and max(abs(u-v) for u,v in zip(a[y],b[y]))<=5:
                prior=projected.get(y,[])
                if len(prior)<3 or np.max(np.abs([a[y],b[y]]-np.median(prior,axis=0)))>18:
                    return False
        if fading:
            return not errors or np.median(errors)<=14
        dy=np.asarray(near)-np.mean(near)
        slopes=dy@edges/(dy@dy)
        scatter=np.asarray(edges)-np.mean(edges,axis=0)-dy[:,None]*slopes
        if not (np.median(errors)<=14 and 2<-slopes[0]<9 and 2<slopes[1]<9
                and np.max(np.abs(scatter))<=3):
            return False
        if self.bottom_at is None:
            self.bottom_at=t
            print('END TAPE bottom confirmed | X=%.3fm | IMU + encoders' % state.x,flush=True)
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

    def history_tail(self,state,info,recent=None):
        """Confirm short, broken tape against recent measured rows in this run."""
        if recent is None:
            recent=list(self.history)[-5:]
        if len(recent)<5 or sum(not p.sparse for _,p,_,_ in recent)<3:
            return False
        # Project each of the last five accepted measurements to the current
        # heading and lateral displacement. Never invent missing image rows.
        estimates={}
        for _,pair,angle,y0 in recent:
            turn=FX*(math.tan(state.angle)-math.tan(angle))
            for row,l,r in pair.points:
                shift=turn+(r-l)*(state.y-y0)/LANE
                if abs(shift)<=20:
                    estimates.setdefault(row,[]).append((l+shift,r+shift))
        reference={}
        for row,edges in estimates.items():
            if len(edges)>=3 and np.max(np.ptp(edges,axis=0))<=18:
                reference[row]=np.median(edges,axis=0)
        # Both boundaries on at least seven recent matching rows near the
        # bottom. Reject a rival scan or a strip still extending up the image.
        earliest=min(p.points[0][0] for _,p,_,_ in recent)
        hits=set()
        misses=set()
        for name in ('rows','secondary','tip_check'):
            for row,l,r in info.get(name,[]):
                if row in reference and max(abs(reference[row]-(l,r)))<=10:
                    hits.add(row)
                else:
                    misses.add(row)
        if len(hits)<7 or len(misses)>2 or hits & misses:
            return False
        first,last=min(hits),max(hits)
        if not (first>=max(75,earliest+3) and last>=86 and 7<=last-first<12):
            return False
        # check_tail compares future frames against the last accepted pose.
        _,_,angle,y0=recent[-1]
        turn=FX*(math.tan(state.angle)-math.tan(angle))
        self.reference={}
        for row,(l,r) in reference.items():
            shift=turn+(r-l)*(state.y-y0)/LANE
            self.reference[row]=(l-shift,r-shift)
        return True

    @staticmethod
    def pose_issue(state):
        if state.mode!='TRACK':return 'mode-'+state.mode
        if not abs(state.angle)<=math.radians(4.25):return 'heading'
        if not abs(state.y)<=.022:return 'lateral'
        if not abs(state.rate)<=14:return 'turn-rate'
        if not abs(state.y+.25*math.sin(state.angle))<state.room-.005:
            return 'clearance'
        return ''

    @staticmethod
    def visible_tail(info):
        # Compare actual paired rows, never parse the diagnostic strings.
        if info.get('tip_check') and not info.get('secondary'):
            # The edge and intensity centres must agree even when an
            # illuminated strip looks narrower in the intensity scan.
            a={y:(l,r) for y,l,r in info['rows']}
            points=info['tip_check']
            return (len(points)>=7 and points[0][0]>=75 and points[-1][0]>=86
                    and 7<=points[-1][0]-points[0][0]<12
                    and all(y in a and abs(sum(a[y])-l-r)<=6
                            and max(abs(a[y][0]-l),abs(a[y][1]-r))<=9
                            for y,l,r in points))
        scans=[]
        for key in ('rows','secondary'):
            points={y:(l,r) for y,l,r in info.get(key,[]) if 75<=y<=90}
            if len(points)<5 or max(points)<86 or max(points)-min(points)>=12:
                return False
            scans.append(points)
        a,b=scans
        common=sorted(a.keys() & b.keys())
        return (len(common)>=5 and common[-1]>=86 and common[-1]-common[0]>=4
                and all(max(abs(u-v) for u,v in zip(a[y],b[y]))<=5 for y in common))

    def start_visible(self,t,state,info):
        def reject(reason):
            self.blocker=('short tape: %s | X=%.3f pairs=%d heading=%+.2f y=%+.1fcm '
                          'rate=%+.1f mode=%s recent=%s reset=%s' %
                          (reason,state.x,len(self.approach),math.degrees(state.angle),
                           100*state.y,state.rate,state.mode,','.join(self.approach_status),
                           self.last_reset))
            return False
        if len(self.approach)!=5 or len(self.approach_status)!=5:
            return reject('need five full images')
        if not 0<t-self.approach[-1][0]<=.15 or t-self.approach[0][0]>.50:
            return reject('stale approach')
        issue=self.pose_issue(state)
        if issue:
            return reject('current '+issue)
        if self.approach_status.count('ok')<4:
            return reject('unstable approach')
        # Only handle a measured alignment excursion. Missing history alone
        # must still fail the original handoff.
        if all(abs(a)<=math.radians(2.5) and abs(y)<=.015
               for _,_,a,y,_ in self.approach):
            return reject('missing standard history')
        if not self.visible_tail(info):
            return reject('short scans disagree')
        recent=[item[:4] for item in self.approach]
        if not self.history_tail(state,info,recent):
            return reject('motion or geometry mismatch')
        self.history=deque(recent,maxlen=10)
        self.speeds=deque((item[4] for item in self.approach),maxlen=10)
        self.last_visible=t
        self.aligning=True
        self.history_match=True
        return True

    def near_end(self,info):
        """Do not let a few distant reflections veto two matching near strips."""
        if not self.visible_tail(info) or info.get('tip_check'):
            return info
        # Only discard a distant cluster when just one scan sees it and
        # it has fewer than the five rows needed to fit an alternative.
        far=[[p for p in info.get(key,()) if p[0]<75] for key in ('rows','secondary')]
        if (not any(far) or all(far) or max(map(len,far))>=5):
            return info
        return dict(info, **{key:[p for p in info.get(key,()) if p[0]>=75]
                             for key in ('rows','secondary')})

    def motion_ready(self,t,state):
        """Allow a history-based transition only inside the final metre."""
        if (not TARGET-WINDOW<=state.x<TARGET
                or len(self.approach)!=5 or len(self.approach_status)!=5
                or not 0<t-self.approach[-1][0]<=.15
                or not 0<t-self.approach[0][0]<=.50
                or self.approach_status.count('ok')!=5
                or self.pose_issue(state) or state.sparse):
            return False
        # With no current boundaries we need room over the entire distance.
        # Never use the shorter visual alignment horizon for this fallback.
        projected=state.y+max(.15,TARGET-state.x)*math.sin(state.angle)
        if (abs(state.angle)>math.radians(3.5)
                or max(abs(state.y),abs(projected))>=state.room-.005):
            return False
        recent=[item[:4] for item in self.approach]
        speeds=[item[4] for item in self.approach]
        if (any(p.sparse for _,p,_,_ in recent)
                or not all(.18<=v<=self.ceiling for v in speeds)
                or any(not 0<b[0]-a[0]<=.15 for a,b in zip(recent,recent[1:]))):
            return False
        # A gap in the ordinary history must be explained by a measured
        # alignment excursion, not by a missing observation.
        return len(self.history)>=5 or any(abs(a)>math.radians(2.5) or abs(y)>.015
                                           for _,_,a,y in recent)

    def remember_approach(self):
        recent=[item[:4] for item in self.approach]
        speeds=[item[4] for item in self.approach]
        self.history=deque(recent,maxlen=10)
        self.speeds=deque(speeds,maxlen=10)
        self.reference={y:(l,r) for y,l,r in recent[-1][1].points}

    def start_from_motion(self,t,state,info):
        """A fresh image with no reliable pair can mark the end of the lane."""
        if not self.motion_ready(t,state):
            return False
        self.remember_approach()
        if not self.check_tail(state,info):
            return False
        self.blocker=''
        self.motion_only=True
        return True

    def enter_half(self,t,state,left,right,markov_age):
        """Switch before the next image. Never restart a previous finish."""
        if self.half or not FINAL_HALF<=state.x<TARGET:
            return
        if not self.active:
            if not -.05<=markov_age<=.22 or not self.motion_ready(t,state):
                return
            self.remember_approach()
            self.motion_only=True
            if not self.begin(t,state,left,right):
                self.motion_only=False
                return
        # A loss before 9.50 already consumed part of the one-metre budget.
        # Keep its timestamps, wheel reference and speed ceiling unchanged.
        self.aligning=False
        self.half=True
        self.blocker=''
        print('FINAL HALF | X=%.3fm remaining=%.3fm | IMU + encoders | target=10.000m' %
              (state.x,TARGET-state.x),flush=True)

    def half_image(self,state,info):
        # A few unrelated candidate rows are common beyond the tape.
        # A coherent displaced pair is a veto, never a steering command.
        for key in ('rows','secondary','edge_rows','weak_points','tip_check'):
            rows=info.get(key,())
            if len(rows)<5:
                continue
            pair,_=fit(rows,min_span=7)
            if pair is None:
                continue
            offsets=[((l+r)*.5-CX-FX*math.tan(state.angle))*LANE/(r-l)
                     for _,l,r in pair.points if r>l]
            if not offsets:
                self.blocker='bad finish geometry'
                return False
            pos=float(np.median(offsets))
            if not (abs(pos)<state.room and abs(pos-state.y)<=.025):
                self.blocker='finish pair conflicts with motion'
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
        if self.half and self.active and state.x>=FINAL_HALF:
            return self.half_image(state,info)
        if info.get('weak_points'):
            # The detector already separated these inliers from stray
            # reflections. Keep them as one scan for the motion veto.
            info=dict(info,rows=info['weak_points'],secondary=[])
        if info.get('tip_check') and info.get('tip_primary'):
            # Only the near-field inliers cross-checked on both tapes.
            info=dict(info,rows=info['tip_primary'],secondary=[])
            if not self.visible_tail(info):
                self.blocker='short edges disagree'
                return False
        # On dark tape the intensity scans can both go empty while short
        # paired edges remain visible. Compare them to measured history.
        # Never duplicate one scan to satisfy the two-scan alignment test.
        if info.get('edge_rows') and not info.get('rows') and not info.get('secondary'):
            info=dict(info,rows=info['edge_rows'])
        info=self.near_end(info)
        if self.active:
            # A new competing pair after tip confirmation must not slip
            # through the ordinary check on a few matching reference rows.
            followup=self.bottom_at is not None and (info.get('rows') or info.get('secondary'))
            if followup or not self.check_tail(state,info):
                if not self.bottom_support(t,state,info):
                    if not self.blocker:
                        self.blocker='bottom confirmation lost X=%.3fm' % state.x
                    return False
                self.blocker=''
                self.corrected+=1
            if self.aligning:
                if self.visible_tail(info):
                    self.last_visible=t
                else:
                    self.aligning=False
            return True
        if not -.05<=markov_age<=.22:
            self.blocker='stale Markov update'
            return False
        stable=(len(self.history)>=5 and 0<t-self.history[-1][0]<=.15
                and state.mode=='TRACK' and abs(state.y)<=.015
                and abs(state.angle)<=math.radians(2.5))
        if stable:
            if sum(pair.recovered for _,pair,_,_ in list(self.history)[-5:])>2:
                self.blocker='too many low-confidence pairs'
                return False
            self.history_match=not self.approaching(info)
            confirmed=not self.history_match or self.history_tail(state,info)
            if not confirmed:
                self.blocker='approaching ends not confirmed'
        else:
            confirmed=self.start_visible(t,state,info)
        if not confirmed and not self.start_from_motion(t,state,info):
            return False
        return self.begin(t,state,left,right)

    def begin(self,t,state,left,right):
        remaining=TARGET-state.x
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
              ' | cruise=%.3f limit=%.3f m/s | evidence=%s' %
              (state.x,remaining,len(self.history),cruise,self.end_limit,
               'last-metre-imu' if self.motion_only else 'short-visible' if self.aligning else
               'history-5' if self.history_match else 'approaching'),flush=True)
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
        if self.aligning:
            if t-self.last_visible>.12 or t-started>.35 or state.travel-travel>.25:
                self.aligning=False
            elif (abs(state.angle)<=math.radians(2.5) and
                  abs(state.y+max(.15,remaining)*math.sin(state.angle))<state.room-.005):
                self.aligning=False
        if abs(state.rate)>14 or abs(state.angle)>math.radians(4.25 if self.aligning else 3.5):
            stop('end tape: heading or turn rate')
        # During visual alignment require clearance past the entire bounded
        # correction segment. Full remaining distance applies on loss of sight.
        horizon=max(.15,min(.25,remaining) if self.aligning else remaining)
        projected=state.y+horizon*math.sin(state.angle)
        if max(abs(projected),abs(state.y))>=state.room-.005:
            stop('end tape: projected lane edge')

"""Supervised straight driving with live paired tape. No saved lane or run logs."""
from contextlib import contextmanager
from pathlib import Path
from time import monotonic as now
from collections import deque, Counter
import argparse, signal, sys, time, math

import hardware as hw
from hardware import stop
from observer import Observer, stamp
from center import Center, LaneGrid, detect, detail, initial
from end_tape import EndTape, TARGET

# Encoder counts per metre measured on this chassis. These are hardware
# constants, independent of the position or spacing of the tape.
SCALE = (7030.952380952381, -7071.428571428572)


class PairLoss(SystemExit):
    # Expose just this image after motor shutdown. Never write it to disk.
    def __init__(self,msg,info):
        super().__init__('STOP no reliable pair on current image | '+detail(info))
        self.msg,self.info=msg,info


def continues_lane(previous,t,pair):
    """Validate a current observation without steering from a previous image."""
    if previous is None or not 0<t-previous[0]<=.18:
        return False
    before={y:(l,r) for y,l,r in previous[1].points if y>=72}
    matches=[]
    for y,l,r in pair.points:
        if y in before:
            a,b=before[y]
            matches.append(max(abs(l-a),abs(r-b))<=24 and abs((r-l)-(b-a))<=22)
    return len(matches)>=5 and sum(matches)>=.8*len(matches)


class Nodes:
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        from autonomous_interfaces.msg import SingleLaneState
        from geometry_msgs.msg import Vector3Stamped
        from sensor_msgs.msg import Image
        self.Vector,self.Lane = Vector3Stamped,SingleLaneState
        self.frames = deque(maxlen=1)
        self.previous_lane=None
        self.last = 0
        self.info={}
        self.used=Counter()
        self.worst=0.
        self.node = rclpy.create_node("track_driver")
        self.shadow = rclpy.create_node("track_markov")
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.ex.add_node(self.shadow)
        q = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(Image,"/camera/image_raw",lambda msg: self.frames.append(msg),q)
        self.pub = self.node.create_publisher(self.Vector,"/track/wheels_yaw",q)
        self.lanes = [self.node.create_publisher(self.Lane,"/track/lane"+str(k),q)
                      for k in (0,1)]
        self.obs = Observer(self.shadow,q)
        self.obs.grid = LaneGrid(self.obs.grid.update)

    def image(self, moving=False, *, end_pose=None):
        if not self.frames:
            return None
        msg=self.frames.pop()
        t=stamp(msg)
        if t<=self.last or not -.05<=time.time()-t<=.18:
            if moving:stop('stale camera')
            return None
        self.last=t
        started=now()
        p=detect(msg,self.info)
        # A remote stripe may be from another lane. While driving only
        # keep the current measured pair if it continues the same boundaries.
        if p is not None and moving and self.info.get('remote_stripe'):
            if not continues_lane(self.previous_lane,t,p):
                self.info.update(source='rejected',reason='lane_change_conflict')
                p=None
        if p is not None and not p.sparse:
            self.previous_lane=(t,p)
        # If each tape has long, independent support but glare alternates
        # between sides, keep the sparse IMU cross-check and speed cap.
        # A short common span in this case does not indicate the finish.
        if (p is not None and p.sparse and end_pose is not None
                and not self.info.get('extended_edges')):
            # Within a qualified finish a weak fit can veto motion, but
            # cannot reset the last five strong poses or update the grid.
            turn=math.radians(end_pose.rate)*max(0.,time.time()-t)
            position=p.lateral(end_pose.angle-turn)
            if (not abs(p.angle+turn-end_pose.angle)<=.075
                    or not abs(position)<end_pose.room
                    or not abs(position-end_pose.y)<=.025):
                self.info['reason']='weak pair conflicts with motion'
            self.info.update(source='rejected',weak_points=p.points)
            p=None
        self.worst=max(self.worst,now()-started)
        self.used[self.info['source']]+=1
        lane=self.Lane()
        lane.header=msg.header
        lane.image_width=640
        lane.valid=p is not None
        lane.left_boundary_px,lane.right_boundary_px=(p.left,p.right) if p else (math.nan,math.nan)
        lane.center_px=(lane.left_boundary_px+lane.right_boundary_px)/2
        lane.error_px=lane.center_px-319.5
        self.lanes[0].publish(lane)
        if moving and p is None:
            raise PairLoss(msg,self.info.copy())
        return p

    def report(self):
        print('VISION | frames=%d primary=%d local=%d sparse=%d glare=%d edge=%d rejected=%d end=%d max=%.1fms' %
              (sum(self.used.values()),self.used['primary'],self.used['local'],
               self.used['primary-sparse']+self.used['local-sparse'],
               self.used['glare'],self.used['edge'],self.used['rejected'],self.used['end'],1000*self.worst))

    def close(self):
        self.ex.shutdown()
        self.shadow.destroy_node()
        self.node.destroy_node()

    def pump(self,wait=0.):
        self.ex.spin_once(timeout_sec=wait)
        for _ in range(3):
            self.ex.spin_once(timeout_sec=0.)

    def motion(self,l,r,yaw):
        m = self.Vector()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.vector.x,m.vector.y,m.vector.z = float(l),float(r),math.radians(yaw)
        self.pub.publish(m)

    def conflict(self):
        others = self.node.get_node_names()
        if any(others.count(k)>1 for k in ("track_driver","track_markov")):
            stop("another track session is active")
        for k in ("lane10","task1_controller","map_route_controller","markov_shadow"):
            if k in others:
                stop("other process: "+k)
        for topic in ("/track/lane0","/track/lane1","/track/wheels_yaw"):
            if self.node.count_publishers(topic)>1:
                stop("unexpected publisher "+topic)

@contextmanager
def motors(limit,ceiling=68):
    ctx = hw.get_context("spawn")
    link,child = ctx.Pipe()
    p = ctx.Process(target=hw.motor,args=(child,limit,ceiling))
    p.start()
    child.close()
    try:
        if not link.poll(5) or link.recv()!="ready":
            stop("driver not ready")
        yield link
    finally:
        link.close()
        p.join(2.)
        if p.exitcode!=0:
            stop("STOP NOT CONFIRMED - CUT MOTOR POWER")

def survey(nodes):
    # No motors. Both passes use the same frame on each retry. These
    # counts are diagnostics only, not another start qualification.
    print('LIVE2 | comparing 45 fresh images | NO DRIVE')
    start=time.time()
    end=now()+6
    rejected=''
    while now()<end and sum(nodes.used.values())<45:
        nodes.pump(.015)
        if nodes.frames and stamp(nodes.frames[-1])<start:
            nodes.frames.clear()
            continue
        last=nodes.last
        pair=nodes.image()
        if last!=nodes.last and not pair:
            rejected=detail(nodes.info)
    nodes.report()
    if rejected:print('Last rejection | '+rejected)


def acquire(nodes,body,pwm):
    # Never adopt the starting offset as a target. Measure seven fresh,
    # consistent pairs after any waiting, including after GO.
    nodes.frames.clear()
    nodes.used.clear()
    nodes.worst=0.
    nodes.info.clear()
    grid=nodes.obs.grid=LaneGrid(nodes.obs.grid.update)
    samples=[]
    start=time.time()
    end=now()+6
    while now()<end:
        nodes.pump(.015)
        last=nodes.last
        pair=nodes.image()
        if nodes.last==last:continue
        if not .025<=nodes.last-last<=.15:
            samples.clear()
        if not pair or pair.recovered or nodes.last<start:
            samples.clear()
            continue
        samples.append(pair)
        if len(samples)>=7:
            break
    else:
        nodes.report()
        stop('need seven fresh, stable pairs | '+(detail(nodes.info) or 'no fresh image'))
    nodes.pump()
    nodes.conflict()
    if nodes.node.count_publishers('/camera/image_raw')!=1:
        stop('expected one camera publisher')
    angle,y=initial(samples)
    print('LIVE2 | %d rows | offset %+.1f cm | heading %+.1f deg | image shift %+.1f px' %
          (len(pair.points),100*y,math.degrees(angle),pair.shift))
    print('Vision',nodes.info['source'],detail(nodes.info))
    state=Center(angle,y,body,pwm)
    # Reinitialize the lateral belief using this run's pose only. All
    # subsequent updates use ROS measurements, never a saved reference.
    if not grid.count:
        stop('no Markov updates on ROS')
    grid=nodes.obs.grid=LaneGrid(grid.update)
    grid.a=angle
    grid.camera(nodes.last,pair.left,pair.right,0)
    return state


def stationary(nodes,bus,args):
    print('Keep still | checking camera, gyro and encoders | NO DRIVE')
    zero=hw.bias(bus)
    reader=hw.WheelReader(bus,slow=True)
    imu=hw.GyroReader(bus)
    origin=reader.read()
    for _ in range(50):
        if abs(imu.read()-zero)>5 or max(map(abs,hw.delta(reader.read(),origin)))>2:
            stop('movement during static check')
        time.sleep(.02)
    if imu.retries:
        stop('inspect IMU connection')
    if args.mode=='check':
        survey(nodes)
    state=acquire(nodes,args.body_cm,args.pwm)
    if max(map(abs,hw.delta(reader.read(),origin)))>2:
        stop('wheels moved during check')
    l,r=state.command(.02,1.,None)
    turn='RIGHT' if l>r else 'LEFT' if r>l else 'STRAIGHT'
    print('Estimated initial steering',turn,'| gyro bias %.2f deg/s' % zero)
    print('STATIC CHECK PASSED | NO DRIVE')


def drive(nodes,bus,link,args):
    import rclpy
    finish=EndTape(args.pwm) if args.mode=='finish' else None
    nodes.finish=finish
    print('Keep still for fresh IMU and camera readings')
    bias=hw.bias(bus)
    reader=hw.WheelReader(bus,slow=True,verify_motion=finish is not None)
    nodes.motion_reader=reader
    imu=hw.GyroReader(bus)
    initial_counts=reader.read()
    state=acquire(nodes,args.body_cm,args.pwm)
    g=nodes.obs.grid
    origin=reader.read()
    sample_time=reader.last_time
    if max(map(abs,hw.delta(origin,initial_counts)))>2:
        stop('wheels moved while acquiring lane')
    last=base=[0,0]
    tick=seen=clock=report=start=now()
    progress=[tick,tick]
    previous=speed=0.
    slow_until=start
    prior_reason=''
    prior_pwm=30
    while rclpy.ok():
        t=now()
        dt=t-tick
        if not 0<=dt<=.10 or t-start>=args.limit:
            stop('time limit or loop stall')
        tick=t
        retries=imu.retries
        z=imu.read()-bias
        if imu.retries!=retries:
            slow_until=t+1.
        counts = hw.delta(reader.read(),origin)
        sample_dt=reader.last_time-sample_time
        sample_time=reader.last_time
        if not 0<=sample_dt<=.10:
            stop('encoder timing gap')
        if t-clock>=.16:
            try:
                hw.guard_ticks(base,counts)
            except SystemExit:
                print("ENC window",round(t-clock,4),base,counts,"raw",reader.reads,flush=True)
                raise
            clock,base = t,counts
        for i,c in enumerate(counts):
            if c!=last[i]:
                progress[i] = t
            if t-progress[i]>.45:
                stop("stalled encoder "+str(i))
        last = counts
        l,r = [c/k for c,k in zip(counts,SCALE)]
        if min(l,r)<-.02 or abs(l-r)>(.10+.025*previous):
            stop("wheel mismatch")
        if (l+r)/2-previous>.15 or (l+r)/2<previous-.02:
            stop("encoder jump")
        if sample_dt>.001:
            speed += min(1,sample_dt/.10)*(((l+r)/2-previous)/sample_dt-speed)
        previous = (l+r)/2
        if speed>1.25 or speed<-.08:
            stop("implausible speed")
        before_x=state.x
        state.predict(dt,l,r,z)
        if finish and not finish.active:
            finish.speed_check(state,speed)
        if finish and state.x>=args.metres:
            # End the motor context before any additional image work or I/O.
            nodes.at_stop=(origin,counts)
            nodes.crossing=(before_x,state.x,speed)
            return state.x,now()-start
        nodes.motion(l,r,math.degrees(state.angle))
        nodes.pump()
        if finish and args.metres==TARGET:
            finish.enter_half(t,state,l,r,time.time()-g.cam)
        try:
            hold_weak=(finish and args.metres==TARGET and
                       (finish.active or finish.motion_ready(t,state)))
            p=nodes.image(moving=True,end_pose=state if hold_weak else None)
        except PairLoss as loss:
            if (not finish or args.metres!=TARGET or
                    not finish.accept_loss(t,state,l,r,loss.info,loss.msg,time.time()-g.cam)):
                raise
            nodes.used['rejected']-=1
            nodes.used['end']+=1
            nodes.info['source']=('last-metre-imu' if finish.motion_only else
                                  'short-visible' if finish.aligning else 'imu+enc')
            # A fresh image without markings is not a lane observation.
            # Do not refresh the Markov camera timestamp or reuse a pair.
            seen=t
            p=None
        if p is not None:
            seen=t
            if finish and finish.active:
                finish.observe(t,p,state,speed)
            if finish and finish.half:
                # Check a strong reacquisition, but do not pull the vehicle
                # towards a different stripe as the course passes out of view.
                turn=math.radians(state.rate)*max(0.,time.time()-nodes.last)
                pos=p.lateral(state.angle-turn)
                if not (abs(pos)<state.room and abs(pos-state.y)<=.025):
                    stop('final half: lane conflicts with motion')
            else:
                state.observe(p,time.time()-nodes.last)
            if finish and not finish.active:
                finish.observe(t,p,state,speed)
        age=time.time()-nodes.last
        if now()-seen>.15 or not -.05<=age<=.20:
            stop('camera timeout')
        if t-start>.30 and (not g.predictions or not -.05<=time.time()-g.t<=.25):
            stop('ROS odometry timeout')
        ending=finish is not None and finish.active
        if ending:
            finish.guard(t,state,l,r,speed)
            if t<slow_until or now()-seen>.14:
                stop('end tape: sensor interruption')
        elif not -.05<=time.time()-g.cam<=.80:
            stop('Markov observation timeout')
        y,sd=g.summary()
        if not math.isfinite(y+sd):
            stop('invalid Markov estimate')
        markov_age=time.time()-g.cam
        markov=y if not ending and g.count>=3 and sd<=.025 and markov_age<=.22 else None
        reasons=[]
        if t<slow_until:reasons.append('gyro-retry')
        if not ending and t-seen>.10:reasons.append('camera-gap')
        if not ending and markov is None:
            if g.count<3:reasons.append('markov-start')
            if sd>.025:reasons.append('markov-spread')
            if markov_age>.22:reasons.append('markov-age')
        slow=t<slow_until or (not ending and markov is None)
        gap_cap=None
        if not ending and t-seen>.10:
            if (finish and args.metres==TARGET and not slow and age<=.18
                    and now()-seen<.12):
                gap_cap=finish.gap_limit(state,t-seen,prior_pwm)
            if gap_cap is None or gap_cap<=30:
                slow=True
            else:
                state.base=min(state.base,gap_cap)
        if state.mode=='CENTER':reasons.append('centering')
        if state.sparse:reasons.append('sparse')
        reason='+'.join(reasons)
        # If the horizon is collapsing, keep the attained PWM. Continuing
        # to ramp after glare causes the actual wheels to surge into the
        # frozen speed envelope. Do not weaken the encoder guard.
        short_approach=(finish is not None and state.x>=TARGET-1 and
                        len(finish.history)>=3 and
                        (state.base>=52 or
                         all(q.points[0][0]>=69 for _,q,_,_ in list(finish.history)[-3:])))
        cmd=state.command(dt,args.metres-state.x,markov,slow,taper=finish is None,
                          hold=ending or gap_cap is not None or short_approach,
                          align_tail=ending and finish.aligning,
                          boost=bool(finish and not ending and t-seen<=.08 and age<=.14))
        if cmd is None:
            if finish:stop('unexpected end before target')
            return state.x,now()-start
        if not rclpy.ok() or now()-t>.075:
            stop('slow control loop')
        link.send((t,*cmd))
        mean=sum(cmd)/2
        if reason and reason!=prior_reason and mean<prior_pwm:
            print('SLOW X=%.3f PWM=%.0f->%.0f reason=%s gap=%.1fms markov_age=%.1fms sd=%.1fmm' %
                  (state.x,prior_pwm,mean,reason,1000*(t-seen),1000*markov_age,1000*sd),flush=True)
        prior_reason,prior_pwm=reason,mean
        if t>=report:
            print('%s X=%.2f v=%.2f Y=%+.1fcm heading=%+.1f rate=%+.1f PWM=%s MARKOV=%+.1fcm updates=%d %s' %
                  ('END' if ending else state.mode,state.x,speed,state.y*100,math.degrees(state.angle),
                   state.rate,cmd,y*100,g.count,nodes.info['source']))
            report=t+.25
        time.sleep(max(0,.02-(now()-t)))
    stop('ROS shutdown')


def options(argv):
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=['check','fused','finish'],nargs='?',default='check')
    p.add_argument('metres',type=int,nargs='?')
    p.add_argument('pwm',type=int,nargs='?')
    p.add_argument('--body-cm',type=float,default=26.5)
    a=p.parse_args(argv)
    if not 10<=a.body_cm<=33:
        p.error('check chassis width including wheels')
    if a.mode=='finish':
        if a.metres is None and a.pwm is None:
            a.metres,a.pwm=int(TARGET),70
        elif a.metres not in (4,int(TARGET)) or a.pwm not in hw.SPEED_STEPS:
            p.error('finish takes 4 or 10 metres and PWM 70 to 100 in steps of 5')
    elif a.mode=='check':
        if a.metres is not None or a.pwm is not None:p.error('check takes no distance or PWM')
        a.pwm=30
    elif a.metres not in (1,4,10) or a.pwm not in (30,50,70):
        p.error('use fused 1/4/10 metres and PWM 30/50/70')
    a.limit=min(75,5+(a.metres or 1)*7)
    return a


def measure_coast(bus,at_stop):
    """Only after the motor worker has stopped. Estimate extra wheel travel."""
    origin,counts=at_stop
    reader=hw.WheelReader(bus,slow=True)
    reference=None
    start=now()
    while now()-start<1.5:
        time.sleep(.04)
        current=hw.delta(reader.read(),origin)
        if reference is None or max(map(abs,hw.delta(current,reference)))>2:
            reference,since=current,now()
        elif now()-since>=.24:
            extra=[v/k for v,k in zip(hw.delta(current,counts),SCALE)]
            if abs(extra[0]-extra[1])>.035 or min(extra)<-.01 or max(extra)>.5:
                break
            return sum(extra)/2
    return None


def session(nodes,bus,args):
    if args.mode=='finish':
        print('SPRINT | FINISH MODE | %d m PWM %d | no approach ramp | clear space beyond tape' %
              (args.metres,args.pwm))
        if args.metres==TARGET:
            print('Last 1 m: bounded finish. At 9.50 m use IMU + encoders after stable tracking.')
        else:
            print('4 m test requires both lines throughout.')
        print('Encoder speed cutoff %.3f m/s | no obstacle stop' % EndTape(args.pwm).ceiling)
        if args.pwm>70:
            print('Experimental. Verify board and motor ratings, lower steps and clear stopping space.')
    stationary(nodes,bus,args)
    if args.mode=='check':return
    print('Straight lane only | NO obstacle stop | %.1f cm body | %d m PWM %d' %
          (args.body_cm,args.metres,args.pwm))
    token='GO'+str(args.pwm) if args.pwm>=70 else 'GO'
    if input('Clear lane and runout. Keep cutoff in reach. Type '+token+': ').strip()!=token:
        return
    try:
        with motors(args.limit,max(68,args.pwm)) as link:
            x,elapsed=drive(nodes,bus,link,args)
    finally:
        nodes.report()
        if hasattr(nodes,'motion_reader'):
            w=nodes.motion_reader
            print('ENC | rechecked=%d confirmed=%d retries=%d max read=%.2fms' %
                  (w.rechecked,w.confirmed,w.retries,w.max_ms))
            print('SYNC | split checks=%d confirmed=%d' % (w.split_checks,w.split_confirmed))
            print('SPRINT | fifth encoder reads=%d' % w.fifth_reads)
            if w.last_confirmation:
                for label,(step,dt,bound) in zip(('candidate','verified'),w.last_confirmation):
                    print('ENC %s step=%s dt=%.2fms bound=%.1f' %
                          (label,step,dt*1000,bound))
        if getattr(nodes,'finish',None):
            f=nodes.finish
            print('TAIL | motion checks passed=%d' % f.corrected)
            if f.blocker:
                print('END BLOCK | '+f.blocker)
            print('Peak speed %.4f m/s | end wheel delta %s' %
                  (f.peak,('%.2f mm'%(1000*f.peak_delta)) if f.active else 'n/a'))
    if args.mode=='finish':
        # Report only after the motor worker has sent zero and exited.
        print('TARGET STOP | goal=%dm previous=%.5fm request=%.5fm v=%.3fm/s' %
              (args.metres,*nodes.crossing))
    print('FINISH estimated X=%.3fm elapsed=%.2fs' % (x,elapsed))
    if args.mode=='finish':
        coast=measure_coast(bus,nodes.at_stop)
        if coast is None:
            print('ROLL unconfirmed | check physical stop')
        else:
            print('ROLL estimated %+.1f cm | final estimate %.3f m | verify on floor' %
                  (100*coast,x+coast))


def main():
    import fcntl
    import rclpy
    from smbus import SMBus
    args=options(sys.argv[1:])
    signal.signal(signal.SIGHUP,hw.interrupt)
    signal.signal(signal.SIGTERM,hw.interrupt)
    with (Path.home()/'.track_session.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        rclpy.init(args=[])
        try:
            nodes=Nodes()
            try:
                bus=SMBus(1)
                try:session(nodes,bus,args)
                finally:bus.close()
            finally:nodes.close()
        finally:rclpy.try_shutdown()


if __name__=='__main__':
    try:main()
    except PairLoss as failure:
        # The motor context, bus and ROS have all closed by this point.
        print(str(failure),flush=True)
        try:
            from preview import show_failure
            show_failure(failure.msg,failure.info)
        except Exception as e:
            print('No display for stop image:',e)
        sys.exit(1)
    except (KeyboardInterrupt,EOFError,BrokenPipeError):
        sys.exit('Interrupted. Check motor stop')
    except OSError as e:
        sys.exit('STOP device or file error '+str(e))

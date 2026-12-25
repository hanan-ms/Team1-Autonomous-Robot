"""Task 2. Supervised two-lane course. No saved lane or run logs."""
from contextlib import contextmanager
from pathlib import Path
from time import monotonic as now
from collections import deque, Counter
import argparse, signal, sys, time, math, struct

import hardware as hw
from hardware import stop
from observer import Observer, stamp
from road import Course, PROFILES, MID_BOOST
from sonar import Sonar
from center import LANE, Center, LaneGrid, detect, detail, initial
from end_tape import EndTape, TARGET

# Encoder counts per metre measured on this chassis. These are hardware
# constants, independent of the position or spacing of the tape.
SCALE = (7030.952380952381, -7071.428571428572)


class StripeLoss(SystemExit):
    def __init__(self,reason,msg,debug):
        super().__init__(str(reason))
        self.msg,self.debug=msg,debug


class PairLoss(SystemExit):
    # Expose just this image after motor shutdown. Never write it to disk.
    def __init__(self,msg,info,context=""):
        super().__init__('STOP no reliable pair on current image | '+detail(info)+context)
        self.msg,self.info=msg,info


class Nodes:
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        from autonomous_interfaces.msg import SingleLaneState
        from geometry_msgs.msg import Vector3Stamped
        from sensor_msgs.msg import Image,Range
        self.Range=Range
        self.Vector,self.Lane = Vector3Stamped,SingleLaneState
        self.frames = deque(maxlen=1)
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
        self.ranges=self.node.create_publisher(Range,"/track/sonar",q)
        self.pub = self.node.create_publisher(self.Vector,"/track/wheels_yaw",q)
        self.lanes = [self.node.create_publisher(self.Lane,"/track/lane"+str(k),q)
                      for k in (0,1)]
        self.obs = Observer(self.shadow,q)
        self.obs.grid = LaneGrid(self.obs.grid.update)

    def sonar(self,value,age):
        r=self.Range()
        r.header.stamp=self.node.get_clock().now().to_msg()
        ns=r.header.stamp.sec*10**9+r.header.stamp.nanosec-round(max(0,age)*1e9)
        r.header.stamp.sec,r.header.stamp.nanosec=divmod(ns,10**9)
        r.header.frame_id='front_sonar'
        r.radiation_type=0
        r.field_of_view=math.radians(15)
        r.min_range,r.max_range=.02,4.
        r.range=float(value) if value is not None else math.nan
        self.ranges.publish(r)

    def image(self, moving=False, lane_id=0, crossing=False):
        if not self.frames:
            return None
        msg=self.frames.pop()
        t=stamp(msg)
        if t<=self.last or not -.05<=time.time()-t<=.18:
            if moving:stop('stale camera')
            return None
        self.last=t
        self.frame_msg=msg
        started=now()
        p=detect(msg,self.info)
        self.worst=max(self.worst,now()-started)
        self.used['cross' if crossing else self.info['source']]+=1
        lane=self.Lane()
        lane.header=msg.header
        lane.image_width=640
        lane.valid=p is not None and not crossing
        lane.left_boundary_px,lane.right_boundary_px=(p.left,p.right) if p else (math.nan,math.nan)
        lane.center_px=(lane.left_boundary_px+lane.right_boundary_px)/2
        lane.error_px=lane.center_px-319.5
        self.lanes[lane_id].publish(lane)
        if moving and not crossing and p is None:
            raise PairLoss(msg,self.info.copy())
        return p

    def report(self):
        print('VISION | frames=%d primary=%d local=%d sparse=%d rejected=%d end=%d cross=%d max=%.1fms' %
              (sum(self.used.values()),self.used['primary'],self.used['local'],
               self.used['primary-sparse']+self.used['local-sparse'],
               self.used['rejected'],self.used['end'],self.used['cross'],1000*self.worst))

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
        for topic in ("/track/lane0","/track/lane1","/track/wheels_yaw","/track/sonar"):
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
    print('TASK2 | comparing 45 fresh images | NO DRIVE')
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
        if not pair or nodes.last<start:
            samples.clear()
            continue
        samples.append(pair)
        if len(samples)>=7:
            break
    else:
        nodes.report()
        stop('need both strips on fresh frames | '+(detail(nodes.info) or 'no fresh image'))
    nodes.pump()
    nodes.conflict()
    if nodes.node.count_publishers('/camera/image_raw')!=1:
        stop('expected one camera publisher')
    angle,y=initial(samples)
    print('TASK2 | %d rows | offset %+.1f cm | heading %+.1f deg | image shift %+.1f px' %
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


def probe(bus):
    """Identify both I2C endpoints separately. No writes or motor process."""
    print('I2C-1 | read only | keep wheels still | NO DRIVE',flush=True)
    failures=[]
    def imu_id():
        value=bus.read_byte_data(0x68,0x75)
        if value!=0x74:raise ValueError('ID 0x%02x, expected 0x74'%value)
        return value
    for name,read in (('IMU 0x68',imu_id),('ENC 0x34',lambda:hw.enc(bus))):
        try:
            for i in range(8):
                value=read()
                if i==0:first=value
                if read is not imu_id and max(map(abs,hw.delta(value,first)))>2:
                    raise ValueError('wheels moved')
                time.sleep(.012)
        except (OSError,ValueError,struct.error) as error:
            print(name,'FAIL | read',i+1,'|',error,flush=True)
            failures.append(name)
        else:
            print(name,'OK 8/8 |',('ID 0x%02x'%value if read is imu_id
                                   else 'M1/M3 '+str(value)),flush=True)
    if failures:stop('check I2C power and connection | '+', '.join(failures)+' | NO DRIVE')
    print('I2C PASS | NO DRIVE',flush=True)


def gyro_zero(bus):
    try:return hw.bias(bus)
    except OSError as error:stop('IMU 0x68 during gyro setup | '+str(error)+' | NO DRIVE')


def stationary(nodes,bus,args):
    print('Keep still | checking camera, gyro and encoders | NO DRIVE')
    zero=gyro_zero(bus)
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
    return state


def latest_sonar(sonar,course,state):
    """Use the rolling queue already received during camera acquisition."""
    saw_pulse=False
    while True:
        item=sonar.poll()
        if item is None:break
        ts,d=item
        age=now()-ts
        if age<-.01:stop('future sonar stamp')
        if age>.42:continue
        if d is not None and (math.isnan(d) or d<3.40):
            stop('unexpected obstacle at start')
        course.ping(ts,d,state)
        saw_pulse |= d is not None
    t=now()
    if t-course.ranges.last>.18:stop('sonar stream stale at start')
    if not saw_pulse:
        course.begin_wait(t,state)
    elif course.ranges.value==math.inf:
        course.new_lane=True
    course.fresh(t,state)


def drive(nodes,bus,link,args,sonar):
    import rclpy
    finish=EndTape()
    course=Course(args.metres,args.offset)
    lock_time=-1e6
    print('Keep still for fresh IMU and camera readings')
    bias=gyro_zero(bus)
    reader=hw.WheelReader(bus,slow=True)
    imu=hw.GyroReader(bus)
    initial_counts=reader.read()
    state=acquire(nodes,args.body_cm,args.pwm)
    g=nodes.obs.grid
    latest_sonar(sonar,course,state)
    origin=reader.read()
    if max(map(abs,hw.delta(origin,initial_counts)))>2:
        stop('wheels moved while acquiring lane')
    last=base=[0,0]
    tick=seen=clock=report=start=now()
    nodes.phase_seconds=Counter()
    nodes.reason_seconds=Counter()
    last_phase=last_reason=None
    progress=[tick,tick]
    previous=speed=0.
    slow_until=start
    while rclpy.ok():
        t=now()
        dt=t-tick
        if not 0<=dt<=.10 or t-start>=args.limit:
            stop('time limit or loop stall')
        if last_phase is not None:
            nodes.phase_seconds[last_phase]+=dt
            nodes.reason_seconds[last_reason]+=dt
        tick=t
        retries=imu.retries
        z=imu.read()-bias
        if imu.retries!=retries:
            slow_until=t+1.
        counts = hw.delta(reader.read(),origin)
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
        if dt>.001:
            speed += min(1,dt/.10)*(((l+r)/2-previous)/dt-speed)
        previous = (l+r)/2
        if speed>1.25 or speed<-.08:
            stop("implausible speed")
        state.predict(dt,l,r,z)
        nodes.last_x=state.x
        if state.x>=args.metres:
            course.complete()
            nodes.at_stop=(origin,counts)
            return state.x,now()-start
        while True:
            sample=sonar.poll()
            if sample is None:break
            ts,d=sample
            if not -.01<=now()-ts<=.18:stop('delayed sonar data')
            course.ping(ts,d,state)
            nodes.sonar(d,now()-ts)
        nodes.motion(l,r,math.degrees(state.angle))
        nodes.pump()
        prior=nodes.last
        try:
            p=nodes.image(True,course.lane,course.turn is not None)
        except PairLoss as loss:
            if (course.align or course.final_entry is not None or course.step!=2
                    or not finish.accept_loss(t,state,l,r,loss.info,loss.msg,time.time()-g.cam)):
                reason=finish.blocker or 'outside final straight'
                raise PairLoss(loss.msg,loss.info,' | '+course.phase+' | '+reason) from None
            nodes.used['rejected']-=1
            nodes.used['end']+=1
            nodes.info['source']='imu+enc'
            p=None
        age=time.time()-nodes.last
        if prior!=nodes.last:
            seen=t
            if course.turn:
                try:course.turn.guard(t,state)
                except SystemExit as failure:
                    if course.turn.debug:
                        raise StripeLoss(failure,course.turn.last_frame,course.turn.debug) from None
                    raise
                if course.turn.frame(t,state,nodes.frame_msg,p,age):
                    course.crossed(t,state)
                    lock_time=t
                p=None
            elif p is not None:
                if finish.active:finish.observe(t,p,state)
                state.observe(p,age,align=course.align is not None)
                if course.align:
                    try:
                        if course.align.frame(t,state,nodes.frame_msg,p,age):
                            course.align=None
                    except SystemExit as failure:
                        if course.align.debug:
                            raise StripeLoss(failure,course.align.last_frame,course.align.debug) from None
                        raise
                if course.step==2:
                    course.final_frame(state,p,age)
                    if course.final_entry is None and not finish.active:finish.observe(t,p,state)
        if now()-seen>.15 or not -.05<=age<=.20:stop('camera timeout')
        if t-start>.30 and (not g.predictions or not -.05<=time.time()-g.t<=.25):
            stop('ROS odometry timeout')
        if not course.turn and not finish.active and t-lock_time>.30 and not -.05<=time.time()-g.cam<=.80:
            stop('Markov observation timeout')
        y,sd=g.summary()
        if not math.isfinite(y+sd):stop('invalid Markov estimate')
        age_cam=time.time()-g.cam
        markov=(y-course.lane*LANE if g.count>=3 and sd<=.025
                and -.05<=age_cam<=.22 and not finish.active else None)
        try:course.check(t,state,p if t>=slow_until and markov is not None else None,speed)
        except SystemExit as failure:
            if course.align and course.align.debug and 'target not centered' in str(failure):
                raise StripeLoss(failure,course.align.last_frame,course.align.debug) from None
            raise
        if course.turn:
            if t<slow_until:stop('IMU interruption during change')
            reason='change'
            try:
                cmd=course.turn.command(t,state)
            except SystemExit as failure:
                if course.turn.debug:
                    raise StripeLoss(failure,course.turn.last_frame,course.turn.debug) from None
                raise
        else:
            if finish.active:
                finish.guard(t,state,l,r,speed)
                if t<slow_until:stop('IMU interruption at finish')
            slow=t<slow_until or (not finish.active and t-lock_time>.22 and
                                  (t-seen>.10 or markov is None))
            cap=course.cap(state)
            cmd=state.command(dt,args.metres-state.x,markov,slow,taper=False,
                              hold=finish.active or t-lock_time<.10,cap=cap,
                              align=course.align is not None)
            if course.align:reason='align'
            elif course.final_entry is not None or state.mode=='CENTER':reason='center'
            elif slow:reason='sensor'
            elif finish.active:reason='end-hold'
            elif state.sparse:reason='sparse'
            elif course.wait_since is not None:reason='range-search'
            elif cap<args.pwm:reason='approach'
            elif state.base<args.pwm:reason='ramp'
            else:reason='cruise'
        if not rclpy.ok() or now()-t>.075:stop('slow control loop')
        link.send((t,*cmd))
        last_phase='END' if finish.active else course.phase
        last_reason=reason
        if t>=report:
            label=last_phase
            source=('used=%s corrected=%+.1fcm | %s'%(course.turn.stripes,100*course.turn.trim,course.turn.reason)
                    if course.turn else nodes.info['source'])
            if course.align:source+=' | '+course.align.status+' good='+str(course.align.good)
            source+=' | pwm_max=%d mean=%.0f reason=%s'%(args.pwm,sum(cmd)/2,reason)
            print('%s X=%.2f v=%.2f Yroad=%+.1fcm yaw=%+.1f PWM=%s range=%s MARKOV=%+.1fcm %s' %
                  (label,state.x,speed,100*(course.lane*LANE+state.y),math.degrees(state.angle),
                   cmd,course.ranges.text(),100*y,source))
            report=t+.25
        time.sleep(max(0,.02-(now()-t)))
    stop('ROS shutdown')


def options(argv):
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=['probe','check','first','full'],nargs='?',default='check')
    p.add_argument('pwm',type=int,nargs='?',choices=sorted(PROFILES))
    p.add_argument('--body-cm',type=float,default=26.5)
    a=p.parse_args(argv)
    if not 26.5<=a.body_cm<=33:p.error('check body width including wheels, cm')
    if a.mode not in ('first','full') and a.pwm is not None:p.error('no PWM argument for this mode')
    a.offset=0.
    a.pwm=a.pwm or 32
    a.metres=5 if a.mode=='first' else 10
    a.limit=5+7*a.metres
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


def session(nodes,bus,args,sonar):
    if args.mode=='check':
        probe(bus)
        state=stationary(nodes,bus,args)
        latest_sonar(sonar,Course(10),state)
        print('CHECK DONE | NO DRIVE')
        return
    print('TASK2 PACE | lane change at 1.50 m | keep still until start')
    print('Right start | right obstacle 4m, left obstacle 8m | %d m | PWM %d turn %d' %
          (args.metres,args.pwm,PROFILES[args.pwm]))
    if args.pwm in MID_BOOST:
        print('Experimental | straight max %d | normal turn entry %d, middle up to %d | center 30' %
              (args.pwm,PROFILES[args.pwm],PROFILES[args.pwm]+MID_BOOST[args.pwm]))
    print('Enclosed test only. Verify first 3m, passing lanes and runout clear. Physical cutoff in reach.')
    print('No initial echo: supervised approach only. Sonar may be unavailable.')
    token='GO'+str(args.pwm)
    if input('Type '+token+': ').strip()!=token:return
    try:
        with motors(args.limit,max(68,args.pwm)) as link:
            x,elapsed=drive(nodes,bus,link,args,sonar)
    finally:
        nodes.report()
        if hasattr(nodes,'phase_seconds'):
            for label,counts in [('PHASE',nodes.phase_seconds),('REASON',nodes.reason_seconds)]:
                print(label+' seconds | '+' '.join('%s=%.2f'%(k,v) for k,v in counts.items()))
        if hasattr(nodes,'last_x'):print('Last X estimate %.3f m'%nodes.last_x)
    print('FINISH estimated X=%.3fm elapsed=%.2fs' % (x,elapsed))
    coast=measure_coast(bus,nodes.at_stop)
    if coast is None:print('ROLL unconfirmed')
    else:print('ROLL estimated %+.1f cm | final estimate %.3f m | verify on floor'%(100*coast,x+coast))


def main():
    import fcntl
    args=options(sys.argv[1:])
    signal.signal(signal.SIGHUP,hw.interrupt)
    signal.signal(signal.SIGTERM,hw.interrupt)
    with (Path.home()/'.track_session.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        from smbus import SMBus
        if args.mode=='probe':
            bus=SMBus(1)
            try:return probe(bus)
            finally:bus.close()
        import rclpy
        rclpy.init(args=[])
        try:
            nodes=Nodes()
            try:
                bus=SMBus(1)
                try:
                    with Sonar() as sonar:session(nodes,bus,args,sonar)
                finally:bus.close()
            finally:nodes.close()
        finally:rclpy.try_shutdown()


if __name__=='__main__':
    try:main()
    except StripeLoss as failure:
        print(str(failure),flush=True)
        try:
            from preview import show_stripes
            show_stripes(failure.msg,failure.debug)
        except Exception as e:
            print('No display for turn image:',e)
        sys.exit(1)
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

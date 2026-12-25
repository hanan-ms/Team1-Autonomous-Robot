"""Integrate synchronized wheel travel and gyro yaw without assuming a whole turn is one arc."""
import bisect
import math

def interpolate(history, stamp_ns):
    if len(history)<2 or not history[0][0]<=stamp_ns<=history[-1][0]:
        return None
    i=bisect.bisect_left(history,(stamp_ns,-math.inf))
    if history[i][0]==stamp_ns:return history[i][1]
    t0,v0=history[i-1];t1,v1=history[i]
    return v0+(v1-v0)*(stamp_ns-t0)/(t1-t0)

def body_motion(wheel, gyro, start_ns, end_ns):
    """Return signed distance, yaw, body dx/dy and absolute travel/rotation.

    Histories must have strictly increasing stamps and bracket both endpoints.
    Wheel and gyro samples are linearly interpolated at the union of their knots.
    Each short segment uses the exact constant-curvature arc for that segment.
    """
    first_w,first_a=interpolate(wheel,start_ns),interpolate(gyro,start_ns)
    if first_w is None or first_a is None or end_ns<start_ns:
        raise ValueError('Motion interval is not bracketed by wheel and gyro data')
    stamps=sorted({start_ns,end_ns}|{t for h in (wheel,gyro) for t,_ in h if start_ns<t<end_ns})
    previous_w,previous_a=first_w,first_a
    dx=dy=travelled=rotated=0.
    for t in stamps[1:]:
        w,a=interpolate(wheel,t),interpolate(gyro,t)
        if w is None or a is None:raise ValueError('Motion interval is not bracketed by wheel and gyro data')
        ds,da=w-previous_w,a-previous_a
        half=da/2.
        arc=ds*(math.sin(half)/half if abs(half)>1e-12 else 1.)
        heading=(a+previous_a)/2.-first_a
        dx+=arc*math.cos(heading);dy+=arc*math.sin(heading)
        travelled+=abs(ds);rotated+=abs(da)
        previous_w,previous_a=w,a
    return previous_w-first_w,previous_a-first_a,dx,dy,travelled,rotated

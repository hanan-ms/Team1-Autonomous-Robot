"""HC-SR04 test for Raspberry Pi 5, Ubuntu 24.04. No extra packages.
TRIG: physical 16 (GPIO23). ECHO: physical 18 (GPIO24) via 3 V divider.
"""
import os
import select
import struct
import time
from contextlib import ExitStack
from pathlib import Path

TRIG, ECHO = 23, 24
# Linux GPIO character device v2, <linux/gpio.h> on ARM64.
CHIP_INFO, REQUEST_LINE, SET_VALUES = 0x8044B401, 0xC250B407, 0xC010B40F
INPUT, OUTPUT, RISING, FALLING = 4, 8, 16, 32
REQUEST = struct.Struct("<64I32sQ264xI24xi")
EVENT = struct.Struct("<QII32x")


def find_rp1():
    from fcntl import ioctl
    denied = None
    for path in sorted(Path("/dev").glob("gpiochip[0-9]*")):
        try:
            with path.open("rb", buffering=0) as chip:
                info = bytearray(68)
                ioctl(chip, CHIP_INFO, info)
                if info[32:64].split(b"\0")[0] == b"pinctrl-rp1":
                    return path
        except PermissionError as exc:
            denied = exc
    if denied is not None:
        raise denied
    raise SystemExit("RP1 GPIO chip not found. Run this on a Raspberry Pi 5.")


def claim(chip, pin, flags, cleanup):
    from fcntl import ioctl
    req = bytearray(REQUEST.pack(pin, *([0]*63), b"hcsr04-test", flags, 1, 0))
    ioctl(chip, REQUEST_LINE, req)
    fd = REQUEST.unpack(req)[-1]
    cleanup.callback(os.close, fd)
    return fd


def write_trigger(fd, value):
    from fcntl import ioctl
    ioctl(fd, SET_VALUES, struct.pack("<QQ", value, 1))


def open_lines(cleanup):
    try:
        with ExitStack() as direct:
            path = find_rp1()
            with path.open("rb", buffering=0) as chip:
                e = claim(chip,ECHO,INPUT|RISING|FALLING,direct)
                t = claim(chip,TRIG,OUTPUT,direct)
            cleanup.enter_context(direct.pop_all())
            print("GPIO ready |",path,"| 23/24 | direct",flush=True)
            return e,t
    except PermissionError:
        from gpio_access import request_lines
        return request_lines(cleanup)


def read_pulse(trig, echo):
    # Kernel edge timestamps avoid timing the pulse in a Python polling loop.
    start = time.monotonic_ns()
    try:
        write_trigger(trig, 1)
        end = time.monotonic_ns() + 15_000
        while time.monotonic_ns() < end:
            pass
    finally:
        write_trigger(trig, 0)
    rise = None
    while True:
        # Give an observed leading edge more time to finish. A pin stuck
        # high or low is never a complete out-of-range pulse.
        deadline = start + (45_000_000 if rise is None else 70_000_000)
        wait = (deadline - time.monotonic_ns()) / 1e9
        if wait <= 0 or not select.select([echo], [], [], wait)[0]:
            return None, 'no_rise' if rise is None else 'no_fall'
        stamp, edge, pin = EVENT.unpack(os.read(echo, EVENT.size))
        if stamp < start or pin != ECHO:
            continue
        if stamp>deadline:
            return None,'late_edge'
        if edge == 1:
            if rise is not None:return None,'extra_rise'
            rise = stamp
        elif edge == 2 and rise is not None:
            if stamp<=rise:return None,'invalid_edges'
            cm = (stamp - rise) / 58_000
            # No edges (None) is distinct from a complete out-of-range pulse.
            # Never discard an extremely close echo as if the way were clear.
            if cm<=400:return cm,'measured'
            return float('inf'),'long_pulse' if stamp-start>45_000_000 else 'over4m'


def measure(trig,echo):
    return read_pulse(trig,echo)[0]



class Sonar:
    """Background measurements. Each ping is consumed at most once."""
    def __init__(self):
        import threading
        from collections import deque
        self.results = deque(maxlen=8)
        self.last_status=None
        self.quit = threading.Event()
        self.thread = threading.Thread(target=self.worker, daemon=True)
        self.error = None

    def worker(self):
        try:
            with self.cleanup:
                e,t = self.lines
                write_trigger(t,0)
                while not self.quit.wait(.070):
                    cm,status = read_pulse(t,e)
                    self.results.append((time.monotonic(), None if cm is None else cm*.01,status))
        except BaseException as exc:
            self.error = str(exc)

    def poll(self):
        if self.error is not None:
            raise SystemExit("STOP GPIO: "+self.error)
        if not self.results:return None
        t,d,self.last_status=self.results.popleft()
        return t,d

    def __enter__(self):
        # Finish permission prompts before starting any sensor timeouts.
        self.cleanup = ExitStack()
        try:
            self.lines = open_lines(self.cleanup)
            self.thread.start()
        except BaseException:
            self.cleanup.close()
            raise
        return self

    def __exit__(self,*args):
        self.quit.set()
        self.thread.join(.3)

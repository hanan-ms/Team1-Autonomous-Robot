#!/bin/bash
# SPRINT TILT. Start only the selected mode.
set -e
export PYTHONDONTWRITEBYTECODE=1
case "${1:-check}" in
  check|view|finish|auto70|auto100) ;;
  *) echo 'Usage: bash start.sh check | view | finish | auto70 | auto100' >&2; exit 2 ;;
esac
if (( $# > 1 )); then exit 2; fi
export SPRINT_DIR="$(cd -- "$(dirname -- "$0")" && pwd -P)"
source /opt/ros/jazzy/setup.bash
cd "$HOME"
exec /usr/bin/python3 - "${1:-check}" 3<&0 <<'PY'
import errno
import fcntl
import os
from pathlib import Path
import pty
import re
import select
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

home = Path.home()
mode = sys.argv[1]
script = Path(os.environ["SPRINT_DIR"]) / "run.sh"
camera = home / "autonomous_pi/camera_runtime/camera"
topic = "/camera/image_raw"
pipeline = ("libcamerasrc ! video/x-raw,format=NV12,width=640,height=480,"
            "framerate=15/1,colorimetry=bt709 ! queue max-size-buffers=1 "
            "leaky=downstream ! videoconvert")


def interrupt(sig, frame):
    raise KeyboardInterrupt


def stop_group(proc):
    if proc is None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    # Leave motor shutdown and cleanup to the original controller's SIGINT path.
    proc.wait()


def prompt(line, token):
    line = re.sub(rb"\x1b\[[0-9;]*m", b"", line).strip()
    if re.search(rb"\b(?:error|abort|failed|fault|stop|invalid|denied|cancelled|mismatch)\b", line, re.I):
        return False
    if re.findall(rb"\bGO\d+\b", line, re.I) != [token]:
        return False
    return bool(re.search(
        rb"(?:^|\b(?:type|enter|send|write|confirm|input|start|press)\b.{0,60}?)"
        rb"['\"]?" + token + rb"['\"]?(?:\s+to\s+(?:start|run|drive|move|confirm))?"
        rb"(?:\s+when ready)?\s*[:>?]*$", line, re.I))


def run_task(script, args, cam, node, fresh):
    token = ("GO" + args[-1]).encode()
    master, slave = pty.openpty()
    proc = None
    try:
        proc = subprocess.Popen(["bash", str(script), *args], stdin=slave,
                                stdout=slave, stderr=slave, start_new_session=True,
                                env=dict(os.environ, PYTHONUNBUFFERED="1"))
        os.close(slave)
        slave = None
        deadline = time.monotonic() + 60
        after_ns = None
        recheck_end = None
        sent = False
        tail = b""
        keyboard = os.isatty(3)
        while True:
            if cam is not None and cam.poll() is not None:
                raise SystemExit("Camera process exited. Stopping task.")
            if not sent:
                # Service the camera while the child is silent as well as
                # while it prints its checks. Keep the PTY responsive.
                rclpy.spin_once(node, timeout_sec=0.01)
                if recheck_end is not None and time.monotonic() >= recheck_end:
                    fresh(after_ns, expired=True)
                if time.monotonic() > deadline:
                    raise SystemExit("No matching start prompt within 60 seconds.")
            ready, _, _ = select.select([master, 3] if keyboard else [master], [], [],
                                        0.05 if sent else 0.01)
            if 3 in ready:
                data = os.read(3, 1024)
                if not data:
                    raise KeyboardInterrupt
                if sent:
                    os.write(master, data)
                else:
                    raise SystemExit("Keyboard input during startup. Cancelled.")
            if master in ready:
                try:
                    data = os.read(master, 8192)
                except OSError as exc:
                    if exc.errno != errno.EIO:
                        raise
                    break
                if not data:
                    break
                os.write(1, data)
                tail = (tail + data).split(b"\n")[-1][-512:]
            elif proc.poll() is not None:
                break
            elif not sent and prompt(tail, token):
                if after_ns is None:
                    after_ns = time.time_ns()
                    recheck_end = min(deadline, time.monotonic() + 2.0)
                    print("\nCAMERA_RECHECK | waiting for 3 new frames | NO DRIVE", flush=True)
                if not fresh(after_ns):
                    continue
                if time.monotonic() >= recheck_end:
                    fresh(after_ns, expired=True)
                if cam is not None and cam.poll() is not None:
                    raise SystemExit("Camera process exited. Start cancelled.")
                print("CAMERA_RECHECK_OK | 1 publisher, 3 new frames", flush=True)
                os.write(master, token + b"\n")
                sent = True
                node.destroy_node()
                rclpy.shutdown()
        rc = proc.wait()
        if not sent:
            print(f"No automatic confirmation sent. Expected {token.decode()}.", flush=True)
            return rc or 1
        return rc
    finally:
        stop_group(proc)
        os.close(master)
        if slave is not None:
            os.close(slave)


def main():
    lock = (home / ".track-run.lock").open("a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit("Another track command is already active.")
    if not script.is_file():
        raise SystemExit(f"Missing {script}")
    if mode.startswith("auto"):
        args = ["finish","10",mode[4:]]
        print(f"SPRINT FINAL HALF | 9.50 to 10.00 m | AUTO START after checks | PWM {args[-1]} | Ctrl+C cancels", flush=True)
    elif mode=="finish":
        print("SPRINT TILT | 10 m PWM 100 | manual GO100 after checks", flush=True)
    else:
        print(f"SPRINT TILT | {mode} | NO DRIVE", flush=True)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("track_camera_check")
    cam = None
    stamps = []

    def image(msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if ((msg.width, msg.height) != (640, 480) or msg.step < msg.width
                or len(msg.data) != msg.step * msg.height or stamp <= 0
                or stamp > time.time_ns() + 50_000_000):
            stamps.clear()
        elif stamps and stamp <= stamps[-1]:
            stamps.clear()
        elif not stamps or stamp > stamps[-1]:
            stamps.append(stamp)
            del stamps[:-3]

    def fresh(after_ns=0, *, expired=False):
        publishers = node.count_publishers(topic)
        now = time.time_ns()
        new = sum(s > after_ns and -50_000_000 <= now-s <= 600_000_000 for s in stamps)
        if expired or publishers > 1:
            age = f"{(now-stamps[-1])/1e6:.0f}ms" if stamps else "n/a"
            why = ("Multiple camera publishers" if publishers > 1 else
                   "No camera publisher" if publishers == 0 else "Camera not fresh")
            raise SystemExit(f"{why}. Start cancelled. {topic} publishers={publishers} "
                             f"new_frames={new}/3 last_age={age}")
        return (publishers == 1 and new == 3
                and -50_000_000 <= now - stamps[-1] <= 350_000_000)

    try:
        node.create_subscription(Image, topic, image, qos_profile_sensor_data)
        end = time.monotonic() + 1.5
        while time.monotonic() < end and not node.count_publishers(topic):
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.count_publishers(topic):
            print("Starting the Pi camera...", flush=True)
            cam = subprocess.Popen([
                str(camera), "ros2", "run", "gscam", "gscam_node", "--ros-args",
                "-p", "frame_id:=camera_optical_frame", "-p", "camera_name:=front_camera",
                "-p", "sync_sink:=false", "-p", "use_gst_timestamps:=true",
                "-p", "use_sim_time:=false"], env=dict(os.environ, GSCAM_CONFIG=pipeline),
                start_new_session=True, stdin=subprocess.DEVNULL)
        else:
            print("Using the existing camera publisher.", flush=True)
        end = time.monotonic() + 20
        while not fresh():
            if cam is not None and cam.poll() is not None:
                raise SystemExit("Pi camera exited before streaming.")
            if time.monotonic() > end:
                fresh(expired=True)
            rclpy.spin_once(node, timeout_sec=0.1)
        print("CAMERA_READY", flush=True)
        if mode in ("check", "view", "finish"):
            node.destroy_node()
            rclpy.shutdown()
            args=["finish","10","100"] if mode=="finish" else [mode]
            return subprocess.run(["bash", str(script), *args],stdin=3).returncode
        return run_task(script, args, cam, node, fresh)
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
        stop_group(cam)


for sig in (signal.SIGTERM, signal.SIGHUP):
    signal.signal(sig, interrupt)
try:
    sys.exit(main())
except KeyboardInterrupt:
    sys.exit(130)
PY

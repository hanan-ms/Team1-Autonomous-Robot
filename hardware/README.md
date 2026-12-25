# Raspberry Pi controller reference

The two directories contain the SPRINT and PACE controller sources and their unit tests. Run the following commands from the repository root. The simulation instructions are in the [main README](../README.md).

## Offline tests

Use Linux with Python 3 and NumPy. These test modes exit before opening I²C, GPIO or the motor interface.

```bash
bash hardware/pi_track_sprint/run.sh offline
bash hardware/pi_task2_pace/run.sh offline
```

## On the project robot

The reference setup uses a Raspberry Pi 5 with Ubuntu 24.04, ROS 2 Jazzy, a configured libcamera/GStreamer stack, gscam, Python SMBus, NumPy, SciPy and Tk for previews. The code expects the team's chassis calibration, motor board and encoders on I²C bus 1, a gyro, and an HC-SR04 for PACE. PACE uses GPIO 23 for trigger and GPIO 24 for the level-shifted echo. The installation of the board-specific camera runtime is external to this source repository.

Build the workspace as described in the main README. The scripts use the checkout's `install/setup.bash` by default. Set `AUTONOMOUS_SETUP` for another workspace. The original Pi workspace at `~/autonomous_pi/autonomous_final_ws/install/setup.bash` is a fallback.

### 1. Camera terminal

Start one image publisher. On the team's Pi use its installed camera wrapper. On a system where the camera libraries are already on the default search paths the standard gscam command is sufficient.

```bash
source /opt/ros/jazzy/setup.bash
export GSCAM_CONFIG="libcamerasrc ! video/x-raw,format=NV12,width=640,height=480,framerate=15/1,colorimetry=bt709 ! queue max-size-buffers=1 leaky=downstream ! videoconvert"
camera=()
if [[ -x ~/autonomous_pi/camera_runtime/camera ]]; then
  camera=("$HOME/autonomous_pi/camera_runtime/camera")
fi
"${camera[@]}" ros2 run gscam gscam_node --ros-args \
  -p frame_id:=camera_optical_frame -p camera_name:=front_camera \
  -p sync_sink:=false -p use_gst_timestamps:=true -p use_sim_time:=false
```

### 2. Stationary checks

Keep the robot still. In a second terminal run the check for the selected task. The scripts may request device access.

```bash
bash hardware/pi_track_sprint/run.sh check
bash hardware/pi_task2_pace/run.sh check
```

The driver expects a single publisher on `/camera/image_raw`. The nodes `track_driver` and `track_markov` exchange lane and wheel data. PACE additionally publishes `/track/sonar`. Both controllers use I²C to send motor commands.

### 3. Reference driving configurations

**These modes control physical motors.** Only use them on the calibrated project robot with a clear course, stopping room and a reachable physical cutoff. Run one task at a time. Start with lower PWM settings during commissioning. SPRINT has no obstacle stop. Leave the initial checks and manual confirmation enabled.

| Task | Command | Meaning |
| --- | --- | --- |
| SPRINT | `bash hardware/pi_track_sprint/run.sh finish 10 100` | Straight 10 m course, PWM ceiling 100. The original controller prompts for `GO100`. |
| PACE | `bash hardware/pi_task2_pace/run.sh full 90` | Start in the right lane with obstacles at 4 m and 8 m. Straight PWM ceiling 90, turn entry 48 and mid-turn boost up to 60. The prompt is `GO90`. |

PWM values are controller settings. Read the measured speed from the encoders. A target stop indicates when motor power was cut. Check the final resting position independently.

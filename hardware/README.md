# Raspberry Pi controller reference

The two directories contain [SPRINT HALF](pi_sprint_half) for Task 1 and [PAIR](pi_task2_pair) for Task 2. To run Gazebo, follow the [simulation instructions](../README.md#build-the-simulation).

## Offline tests

From the repository root on Linux with Python 3, NumPy and Tk, run the tests below. Both modes exit before opening I²C, GPIO or the motor interface.

```bash
bash hardware/pi_sprint_half/run.sh offline
bash hardware/pi_task2_pair/run.sh offline
```

## On the project robot

The team uses a Raspberry Pi 5 with Ubuntu 24.04, ROS 2 Jazzy, libcamera, GStreamer, gscam, Python SMBus, NumPy, SciPy and Tk. Both tasks depend on the team's chassis calibration, motor board and encoders on I²C bus 1 and a gyro. PAIR also uses an HC-SR04 with GPIO 23 for trigger and GPIO 24 for the level-shifted echo. The board-specific camera runtime at `~/autonomous_pi/camera_runtime/camera` is installed separately.

Both scripts source `~/autonomous_pi/autonomous_final_ws/install/setup.bash` and import the ROS 2 message `autonomous_interfaces/msg/SingleLaneState`. On the configured team Pi, keep the existing workspace and controller folders. Skip to the camera and stationary checks.

On a **fresh Pi** with the dependencies above and the ROS 2 build tools installed, use this layout. Run this block only if the checkout and both destination paths are unused.

```bash
(
  set -e
  mkdir -p ~/autonomous_pi
  git clone https://github.com/hanan-ms/mct443s-autonomous-robot.git ~/autonomous_pi/autonomous_final_ws
  cd ~/autonomous_pi/autonomous_final_ws
  source /opt/ros/jazzy/setup.bash
  colcon build --merge-install --packages-up-to autonomous_interfaces
  ln -sT "$PWD/hardware/pi_sprint_half" ~/pi_sprint_half
  ln -sT "$PWD/hardware/pi_task2_pair" ~/pi_task2_pair
)
```

### 1. Camera terminal · 640 × 480 at 15 FPS

**Task 1** checks for an existing publisher and starts the camera with the team's wrapper if needed. **Task 2** requires one camera publisher running before the controller starts. If none is active, run the command below and leave this terminal open.

```bash
source /opt/ros/jazzy/setup.bash
export GSCAM_CONFIG="libcamerasrc ! video/x-raw,format=NV12,width=640,height=480,framerate=15/1,colorimetry=bt709 ! queue max-size-buffers=1 leaky=downstream ! videoconvert"
~/autonomous_pi/camera_runtime/camera ros2 run gscam gscam_node --ros-args -p frame_id:=camera_optical_frame -p camera_name:=front_camera -p sync_sink:=false -p use_gst_timestamps:=true -p use_sim_time:=false
```

Wait for `Started stream.` before running PAIR in a second terminal. Keep the camera running until the controller exits. Stop the camera with Ctrl+C afterwards.

### 2. Stationary checks

Keep the robot still. Run the check for the selected task, using a second terminal if the camera is already running. The scripts may request device access.

```bash
bash ~/pi_sprint_half/ready.sh check
bash ~/pi_task2_pair/run.sh check
```

The driver expects a single publisher on `/camera/image_raw`. The nodes `track_driver` and `track_markov` exchange lane and wheel data. PAIR additionally publishes `/track/sonar`. Both controllers use I²C to send motor commands.

### 3. Reference driving configurations

**These modes control physical motors.** Only use them on the calibrated project robot with a clear course, stopping room and a reachable physical cutoff. Run one task at a time. Start with lower PWM settings during commissioning. **Task 1 starts automatically after checks and has no obstacle stop.**

| Task | Command | Meaning |
| --- | --- | --- |
| 1 · SPRINT HALF | `bash ~/pi_sprint_half/ready.sh auto100` | Straight 10 m course, PWM ceiling 100. If the approach checks pass at 9.50 m, the controller uses the IMU and encoders for the final 0.50 m. No manual GO entry. |
| 2 · PAIR | `bash ~/pi_task2_pair/run.sh full 80` | Start in the right lane with obstacles at 4 m and 8 m. Straight PWM 80, nominal turn PWM 48. Enter `GO80` at the prompt. |

PWM values are controller settings. Read the measured speed from the encoders. A target stop indicates when motor power was cut. Check the final resting position independently.

# MCT443s | Autonomous lane following and obstacle avoidance

This ROS 2 Jazzy workspace runs two 10 m driving tasks in Gazebo Harmonic. Both use a differential-drive robot, wheel odometry, an IMU, camera images and front range measurements. The simulation runs without a Raspberry Pi.

The optional [MATLAB and Simulink project](#matlab-and-simulink) compares controllers and localization methods for both tasks.

## Gazebo simulation · Tasks 1 and 2

The five ROS 2 packages are in [src/](src/). For the physical robot, see [Raspberry Pi setup and commands](hardware/README.md).

| Task | Behavior | World | Launch file |
| --- | --- | --- | --- |
| 1 | Follow the center of a single lane and stop at the finish. | [Lane following](src/autonomous_final_description/worlds/task1_lane_following.sdf) | [task1.launch.py](src/autonomous_navigation/launch/task1.launch.py) |
| 2 | Start on the right, pass the first obstacle on the left, return right to pass the second and stop. | [Obstacle avoidance](src/autonomous_final_description/worlds/task2_obstacle_avoidance.sdf) | [task2.launch.py](src/autonomous_navigation/launch/task2.launch.py) |

## Build the simulation

Use Ubuntu 24.04 with [ROS 2 Jazzy Desktop](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) and a graphical display with OpenGL. On Windows use Ubuntu in WSL2 with WSLg. Keep the checkout in your Linux home directory. Open a Bash terminal **in the repository root**, the directory containing this README and `src/`.

Install the additional dependencies once. The ROS package manifests in `src/` declare the per-package dependencies. The commands below use Ubuntu and ROS packages for the system Python interpreter.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y build-essential python3-colcon-common-extensions \
  ros-jazzy-ros-gz ros-jazzy-robot-state-publisher ros-jazzy-cv-bridge \
  ros-jazzy-rqt-image-view ros-jazzy-rqt-graph ros-jazzy-tf2-ros \
  ros-jazzy-rosidl-default-generators python3-numpy python3-scipy python3-opencv
colcon build --merge-install --executor sequential
source install/setup.bash
```

Expect five packages to finish. In each new terminal, return to this directory and source both setup files again.

## Run one task at a time

### Task 1 · Lane following

```bash
ros2 launch autonomous_navigation task1.launch.py
```

Wait for `STACK_READY`. The controller uses the fused pose to follow the lane center. Look for `TASK1_COMPLETE` when the stop command is sent. Press **Ctrl+C** in the launch terminal and let Gazebo shut down before starting Task 2.

### Task 2 · Obstacle avoidance

```bash
ros2 launch autonomous_navigation task2.launch.py
```

Look for `CHANGE_LEFT`, `FOLLOW_LEFT`, `CHANGE_RIGHT`, `FOLLOW_RIGHT_RETURN`, `FINISH_STRAIGHT` and finally `TRACK_COMPLETE`. The controller follows a smooth lane-change path using Pure Pursuit. Press **Ctrl+C** after completion. A stopped vehicle can still have active sensor nodes.

The default cruise limit is 0.80 m/s. Task 2 uses 0.75 m/s for lane changes. Both use a finish coordinate of 10.10 m. Append `view_camera:=false` to a launch command to hide the image viewer. Camera processing stays active.

## Inspect ROS 2 communication

In a second terminal at the repository root, while a simulation is running:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 node list
ros2 topic list -t
ros2 topic echo /localization/pose --once
ros2 topic info /cmd_vel -v
rqt_graph
```

| Package | Role |
| --- | --- |
| [autonomous_final_description](src/autonomous_final_description) | Robot URDF, CAD meshes, sensors, bridge settings and both SDF worlds |
| [autonomous_interfaces](src/autonomous_interfaces/msg) | Lane and obstacle messages |
| [autonomous_perception](src/autonomous_perception) | Detect lane boundaries and process simulated range readings |
| [autonomous_localization](src/autonomous_localization) | Fuse sensor observations with a Markov belief grid and publish the estimated pose |
| [autonomous_navigation](src/autonomous_navigation) | Check sensor readiness, plan paths and publish velocity commands |

The Gazebo bridge supplies `/camera/image_raw`, `/imu/data_raw`, `/odom` and `/ultrasonic/scan`. Perception publishes `/task1/lane` or `/perception/lanes` and `/perception/obstacles`. The controller uses `/localization/pose` and publishes `/cmd_vel`. The two tracking launch files are helpers included by the task launch files.

## Troubleshooting

- **Package not found** — build from the directory containing `src/` and source `install/setup.bash` in the current terminal.
- **Existing simulation detected** — close the previous launch with Ctrl+C. Run each task in a fresh world.
- **No motion** — check for `STACK_READY` and confirm that Gazebo is playing. The startup check allows up to 180 seconds for sensors, transforms and localization.
- **Slow rendering** — close the optional image viewer with `view_camera:=false`. Simulated time can progress more slowly than wall time.

## Raspberry Pi controllers and tests

The [hardware instructions](hardware/README.md) cover installation, camera setup and offline tests. The following commands **drive the physical robot** on the configured Pi. Gazebo runs independently.

| Task | Raspberry Pi source | Command | Start behavior |
| --- | --- | --- | --- |
| 1 | [SPRINT HALF](hardware/pi_sprint_half) | `bash ~/pi_sprint_half/ready.sh auto100` | Automatic after checks. No obstacle stop. |
| 2 | [PAIR](hardware/pi_task2_pair) | `bash ~/pi_task2_pair/run.sh full 80` | Start the camera first. Confirm with `GO80` when prompted. |

## MATLAB and Simulink

The [MATLAB project](matlab/) runs independently of Gazebo. In MATLAB with Simulink installed, set the current folder to the repository root. To inspect the [main model](matlab/autonomous_amr.slx) and run all 12 combinations, use the following commands. Each run writes to a new folder and displays its location.

```matlab
cd matlab
open_system('autonomous_amr.slx')
runRoot = fullfile(pwd, 'local_runs');
if ~isfolder(runRoot), mkdir(runRoot); end
outputDir = tempname(runRoot);
disp(outputDir)
results = compare_all_combinations(struct('OutputFolder', outputDir));
```

[compare_all_combinations.m](matlab/compare_all_combinations.m) tests Pure Pursuit, Stanley and PID with EKF and Markov localization on each task. See the [supplied comparison results](matlab/comparison_results/) and [individual run plots](matlab/project_results_out/). The [original models](matlab/original_model_backups/) are retained for reference.

## CAD credits

See the [CAD conversion and attribution notes](src/autonomous_final_description/THIRD_PARTY_NOTICES.txt).

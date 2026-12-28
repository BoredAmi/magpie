# Magpie: a home-built mobile manipulator (ROS 2)

[![CI](https://github.com/BoredAmi/magpie/actions/workflows/ci.yml/badge.svg)](https://github.com/BoredAmi/magpie/actions/workflows/ci.yml)

Magpie is a differential-drive rover with an SO-101 arm, an RGB-D camera and a lidar. The goal: it maps
a room, finds small objects on the floor, picks them up and puts them in a tray, on its own. The chassis,
electronics, firmware and ROS 2 software are all in this repository.

<p align="center">
  <a href="results/tidy/tidy_sim.mp4"><img src="results/tidy/tidy_sim.gif" width="75%" alt="The robot picks up a block and drops it in the tray (simulation)"></a>
</p>
<p align="center"><em>Simulation: the robot has searched the room, picks up a block and drops it in the tray.
<a href="results/tidy/tidy_sim.mp4">Whole run, five objects (1:45)</a>. How often it works: <a href="results/tidy/README.md">results</a>.</em></p>

## Status

| part | simulation | real robot |
|---|---|---|
| Driving, wheel speed control | working, [measured](#measured-results) | working |
| RealSense D435i (depth, colour, IMU) | working | working |
| Wheel + gyro odometry (EKF) | working, measured | not measured yet |
| Mapping with the RPLIDAR C1 | working, measured | next |
| Arm motion | MoveIt 2, measured | working through LeRobot; ROS 2 driver tested on simulated servos only |
| Autonomous navigation (Nav2) | working, [measured](results/navigation/README.md) | next, after the lidar |
| Finding objects and remembering where they are | working, [measured](results/objects/README.md) | planned |
| Learned object detector (trained on simulated pictures) | working, [94 % found, 98 % precision in an unseen room](results/objects/README.md#which-one-is-better) | planned |
| Picking up small objects | working, [measured](results/pick/README.md) | planned |
| Tidying a room into a tray | working, [15 of 15 objects in 3 new rooms](results/tidy/README.md) | planned |
| Learned grasping compared with classical grasping | | planned |

**All numbers in this README come from simulation** unless a row says otherwise.

## What is in here

- **Drive:** `ros2_control` diff drive (`/cmd_vel` → wheels → `/wheel/odom`), gyro bias
  calibration and a `robot_localization` EKF (wheel odometry + gyro → `odom → base_footprint`).
- **Camera:** RealSense **D435i** hanging under the deck front. Its depth image becomes a
  `LaserScan` (`depth_floor_scan` → `/visual_scan`), its IMU drives the EKF, and `slam_toolbox`
  builds the map when there is no lidar.
- **Arm:** **SO-101** (6 × Feetech ST-3215) with `arm_controller` (JointTrajectoryController) and
  `gripper_controller`, plus a MoveIt 2 config (`jgb_rover_moveit_config`). MoveIt keeps 15 mm away
  from the D435 bracket.
- **Lidar:** **RPLIDAR C1** (Waveshare 26535) on the rear seat. `scan_self_filter` removes the hits on
  the robot itself (`/scan_raw` → `/scan`), and `slam_toolbox` maps from `/scan` with scan matching.
- **Checks:** every stage has an evaluation script with measured numbers ([results](#measured-results)).

Packages keep the `jgb_rover_` prefix, and the robot model is called `arm_rover`. Hardware v2 plan and status:
[`docs/hw_v2_plan.md`](docs/hw_v2_plan.md). Wiring: [`docs/wiring_v2.png`](docs/wiring_v2.png).
Real robot: [`QUICKSTART_REAL_ROBOT.md`](QUICKSTART_REAL_ROBOT.md).

<p align="center">
  <img src="results/arm/0_stowed_render.png" width="49%" alt="arm_rover, arm stowed">
  <img src="results/arm/1_front_pick_render.png" width="49%" alt="arm_rover, arm at front_pick">
</p>
<p align="center"><em>The URDF rendered from its meshes: arm stowed (left) and at front_pick
(fingertips at the floor ~4 cm in front of the body).</em></p>

```
        Gazebo (sim)                         same on the real robot
 ┌────────────────────────────┐   ┌───────────────────────────────────────────────────────┐
 │ wheels (gz_ros2_control)   │──▶│ diff_drive_controller ─▶ /wheel/odom ─┐               │
 │ IMU (at the camera)        │──▶│ imu_bias_calibration ─▶ /imu/data ──▶ EKF ─▶ odom→base │
 │ D435 depth (rgbd sensor)   │──▶│ /camera/depth/image_rect_raw ─▶ depth_floor_scan        │
 │                            │   │      ─▶ /visual_scan ─▶ slam_toolbox ─▶ /map, map→odom │
 │ SO-101 (gz_ros2_control)   │──▶│ arm_controller, gripper_controller ◀─ MoveIt 2          │
 └────────────────────────────┘   └───────────────────────────────────────────────────────┘
```

## Contents

1. [Hardware](#hardware)
2. [Environment and install](#environment-and-install)
3. [Build](#build)
4. [Run](#run)
5. [Arm and MoveIt](#arm-and-moveit)
6. [Topics and frames](#topics-and-frames)
7. [Configuration](#configuration)
8. [Measured results](#measured-results)
9. [Sim to real](#sim-to-real)
10. [Measure on the robot](#measure-on-the-robot)
11. [Repository layout](#repository-layout)

## Hardware

| part | what | in the model |
|------|------|--------------|
| body | printed PETG base + deck on legs, 0.240 × 0.210 m, deck top 0.2035 m | `body_base`, `deck`, `deck_legs` meshes + collision boxes from `robot_spec.yaml` |
| drive | 2 × JGB37-520 12 V 1:90 with AB Hall encoders (3960 counts/rev x4), wheels Ø 87 mm, track 0.270 m | `left/right_wheel_link` |
| casters | 2 × 2" swivel, front and rear | frictionless spheres |
| motor drivers | 2 × BTS7960 (IBT-2) | real only |
| microcontroller | **ESP32 DevKit** (ESP32-WROOM-32), USB-UART 921600 baud, wheel speed loop at 100 Hz | `jgb_rover_hardware/JgbRoverSystem` on the real robot |
| camera + IMU | **RealSense D435i** under the deck front, level, centre 0.1775 m high; its BMI055 IMU at 200 Hz | `camera_link` + depth/colour optical frames; `imu_link` at the camera |
| arm | **SO-101** follower, 6 × ST-3215-C018, 12 V bus through its own 5 A fuse | upstream URDF (commit 141aea7), prefix `arm_` |
| lidar | **RPLIDAR C1**, 0.05–12 m, 10 Hz, on the rear seat + 6 mm plate; laser 0.156 m high, ~250° clear (not to the front) | `laser_link`, `/scan` |
| temperature | MCP9808 **not fitted** for now | `temp_sensor_link` frame; sim sensor behind `temperature:=true` |
| computer | laptop for now (USB-C to the D435i), Raspberry Pi 4 later (blue USB-A 3.0 port) | |
| battery | 12 V 12 Ah AGM | in `mass_properties` |

Every dimension, pose and mass comes from [`robot_spec.yaml`](robot_spec.yaml) (from CAD). Values
still to measure are listed under `to_measure:` and printed as `TO MEASURE` warnings at launch.

## Environment and install

Ubuntu 22.04, **ROS 2 Humble, Gazebo Fortress** (`ign gazebo`). Jazzy/Harmonic names map as
`gz sim` → `ign gazebo`, `gz.msgs.*` → `ignition.msgs.*`, `<gz_frame_id>` → `<ignition_frame_id>`;
`diff_drive_controller` takes `TwistStamped` as on Jazzy (`use_stamped_vel: true`).

```bash
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-robot-localization ros-humble-slam-toolbox \
  ros-humble-nav2-map-server ros-humble-teleop-twist-keyboard ros-humble-xacro \
  ros-humble-joint-state-publisher-gui ros-humble-tf2-tools ros-humble-cv-bridge \
  ros-humble-moveit ros-humble-navigation2 ros-humble-nav2-bringup python3-opencv python3-matplotlib python3-pytest
# real robot only:
sudo apt install ros-humble-realsense2-camera python3-serial
```

**Python packages in `~/.local`** (pip numpy 2.x / OpenCV 5.x, setuptools) break `cv_bridge` and
`colcon`. Launch files set `PYTHONNOUSERSITE=1`; do the same in every shell:

```bash
export PYTHONNOUSERSITE=1
```

A Docker image with the same stack: `docker compose -f docker/compose.yaml build`, then
`docker compose -f docker/compose.yaml run --rm dev` and `build_ws` inside (host network, repository
mounted live). It runs without a GPU; for an NVIDIA one add `-f docker/compose.nvidia.yaml`
(needs `nvidia-container-toolkit`). `docker/run_checks.sh` in the container builds the workspace and runs
the same checks as CI.

## Build

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`robot_spec.yaml` is installed into `jgb_rover_description/config`; rebuild after editing it.

## Run

```bash
ros2 launch jgb_rover_bringup bringup_sim.launch.py            # Gazebo GUI + RViz, arm, depth scan, SLAM
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true
```

Keep the robot still for the first 3 s (gyro bias calibration).

| argument | default | meaning |
|----------|---------|---------|
| `world` | `apartment` | `apartment`, `apartment_slip` (low-friction patches) or an `.sdf` path |
| `arm` | `true` | SO-101 + `arm_controller` + `gripper_controller` |
| `lidar` | `rplidar_c1` | rear lidar on `/scan` (frame `laser_link`); also `ld19`, `rplidar_a1`, `none` |
| `slam_source` | `auto` | scan for SLAM: `lidar` (`/scan`), `camera` (`/visual_scan`); `auto` = lidar if there is one |
| `perception` | `depth` | `depth_floor_scan` on the D435 depth image; `visual`: the old monocular floor scan on the colour image; `none` |
| `slam` | `true` | `slam_toolbox`; `slam_scan_matching` is on with the lidar, off with the camera ([why](#configuration)) |
| `camera_pitch` | spec (0, level) | camera tilt down [rad] |
| `inject_errors` | `false` | left wheel 1.5 % smaller |
| `ekf_imu_accel` | `false` | also fuse IMU forward acceleration |
| `temperature` | `false` | simulated MCP9808 + heatmap (`/temperature_map`); off: not fitted |
| `aruco` | `false` | ArUco detector + map check (colour image) |
| `rviz` | `true` | RViz |
| `headless`, `headless_rendering` | `false` | Gazebo server only; render cameras with EGL (no display) |
| `x`, `y`, `yaw` | 0 | spawn pose (= map origin) |

Gazebo only: `ros2 launch jgb_rover_gazebo sim.launch.py`. Model with joint sliders:
`ros2 launch jgb_rover_description display.launch.py gui:=true`. Save a map:
`ros2 run nav2_map_server map_saver_cli -f my_map --ros-args -p use_sim_time:=true -p save_map_timeout:=20.0`.

### Checks and evaluation scripts

| command | what it checks |
|---------|----------------|
| `ros2 run jgb_rover_description check_spec_frames.py [lidar:=ld19]` | every frame in `robot_spec.yaml` vs the URDF (1 mm / 0.1°), wheel and caster radii, arm mount, optical frames |
| `ros2 run jgb_rover_description check_alignment.py` | visual meshes vs collision primitives |
| `ros2 run jgb_rover_gazebo check_spawn.py` | settling, jitter, 4 contacts after spawn |
| `ros2 run jgb_rover_bringup drive_test.py` | 1 m straight + 360° spin vs ground truth |
| `ros2 run jgb_rover_bringup eval_odometry.py --check nominal` (`injected`) | 3 squares + figure-8: wheel-only vs EKF, PASS/FAIL |
| `ros2 run jgb_rover_bringup waypoint_tour.py` then `eval_map.py map.yaml` | mapping tour through both rooms; map vs world SDF |
| `ros2 run jgb_rover_bringup arm_pose_test.py` | stowed → front_pick → stowed through `arm_controller`, gripper open/close; images to `results/arm/` |
| `ros2 run jgb_rover_moveit_config moveit_cycle_test.py --cycles 10` | MoveIt plan + execute stowed ↔ front_pick; success, planning time, clearance to the D435 bracket |
| `ros2 run jgb_rover_navigation nav_goals_test --goals 10 --seed 1` | Nav2 goals vs ground truth: success, position error, smallest gap |
| `ros2 run jgb_rover_objects compare_detectors` | learned and depth detector on the same stored pictures ([results](results/objects/README.md)) |
| `ros2 run jgb_rover_objects eval_detector` / `eval_memory` | object finding and memory vs true poses ([commands](results/objects/README.md)) |
| `ros2 run jgb_rover_manipulation reachability_study --out results/reachability` | where the arm can pick from the floor (hours of processor time) |
| `ros2 run jgb_rover_tasks pick_test --trials 30 --seed 2` | drive up, pick, lift, judged by the simulator ([commands](results/pick/README.md)) |
| `ros2 run jgb_rover_tasks tidy_test --objects 5 --seed 1` | the whole job: search, fetch, drop in the tray ([commands](results/tidy/README.md)) |
| `ros2 run jgb_rover_navigation nav_safety_test` | drives around a low box only the camera sees; does not drive with the arm out |
| `ros2 run jgb_rover_bringup camera_tilt_study.py` | what the camera sees and arm clearance at each tilt angle |
| `ros2 run jgb_rover_bringup out_and_back.py` | **real robot**, first drive; wheel radius / separation hints |
| `python3 -m pytest ros2_ws/src/jgb_rover_perception/test ros2_ws/src/jgb_rover_temperature/test ros2_ws/src/jgb_rover_navigation/test ros2_ws/src/jgb_rover_objects/test ros2_ws/src/jgb_rover_manipulation/test ros2_ws/src/jgb_rover_tasks/test firmware/test` | unit tests |
| `colcon test --packages-select jgb_rover_hardware` | hardware interface vs a simulated board (`fake_board.py`) |

Test drivers navigate on the ground truth; the estimators only see the sensors.

## Arm and MoveIt

The SO-101 comes from TheRobotStudio/SO-ARM100 (`Simulation/SO101/so101_new_calib.urdf`, commit
`141aea7`, Apache-2.0), vendored in `jgb_rover_description/third_party/so101/`.
`scripts/so101_urdf_to_xacro.py` turns it into the macro `urdf/so101.xacro` (`prefix`, `parent`,
mesh paths). It is mounted at `arm_so101.base_link_in_base_footprint` and faces +x. Named poses
(`stowed`, `front_pick`) come from `robot_spec.yaml`.

```bash
ros2 launch jgb_rover_bringup bringup_sim.launch.py
ros2 launch jgb_rover_moveit_config move_group.launch.py rviz:=true    # MotionPlanning panel: group "arm"
```

- **Groups:** `arm` (chain `arm_base_link` → `arm_gripper_frame_link`, 5 joints, KDL position-only
  IK) and `gripper` (`arm_gripper`). Named states come from the spec, plus `open` / `closed`.
- **D435 bracket padding:** MoveIt plans with its own copy of the URDF (`planning_padding:=true`).
  In it, the D435 + bracket box is 15 mm larger on every side
  (`arm_so101.planning.camera_box_padding`). Gazebo and `robot_state_publisher` keep the plain box.
  Humble's MoveIt has no per-link padding parameter, hence the second model.
- **Limits:** joint velocity 4.7 rad/s (ST-3215 at 12 V; the URDF's 10 is too high), scaled by
  0.5, and acceleration 2 rad/s², all from the spec.
- **Disabled collision pairs:** `config/disabled_collisions.yaml`, written by
  `gen_disabled_collisions.py`. It contains adjacent links, plus links that never move relative to
  each other. Pairs that are always in collision would be listed too; a 2000-state sample found
  none.

## Navigation

```bash
ros2 launch jgb_rover_bringup bringup_sim.launch.py camera_pitch:=0.436
ros2 launch jgb_rover_navigation navigation.launch.py        # then "2D Goal Pose" in RViz
```

- **Two obstacle layers.** The lidar beam is 0.156 m above the floor, so in one shared layer it would erase low
  obstacles that only the camera sees. The lidar covers the sides and back, `/visual_scan` the front.
- **Outline** built from `robot_spec.yaml` ([`footprint.py`](ros2_ws/src/jgb_rover_navigation/jgb_rover_navigation/footprint.py)).
- **Arm gate.** `cmd_vel_gate` passes Nav2's speed commands on only while the arm is stowed. On the real robot it
  only works with `arm_driver:=read_only` or `on`; otherwise a placeholder reports the arm as always stowed.
- Results: [`results/navigation`](results/navigation/README.md). Camera tilt: [`results/camera_tilt`](results/camera_tilt/README.md).

## Tidying up

```bash
ros2 launch jgb_rover_bringup bringup_sim.launch.py camera_pitch:=0.436
ros2 run jgb_rover_tasks tidy_test --objects 5 --seed 1      # puts a tray and objects into the world, counts at the end
ros2 launch jgb_rover_tidy tidy.launch.py camera_pitch:=0.436
```

```mermaid
flowchart LR
  cam[depth + colour] --> det[object_detector] --> mem[object_memory]
  cam --> marker[tray marker]
  lidar --> slam[slam_toolbox] --> nav[Nav2]
  mem --> tree[behaviour tree, C++]
  marker --> server[manipulation_server]
  server -- /tray/pose --> tree
  tree -- NavigateToPose --> nav
  tree -- PickObject, PlaceObject --> server
  server --> arm[arm + gripper controllers]
  nav --> gate[cmd_vel_gate: only with the arm folded or carrying] --> base[wheels]
```

The [tree](ros2_ws/src/jgb_rover_tidy/trees/tidy.xml) delivers what is in the gripper, else fetches the next known object, else
goes to the next search point. It checks on the costmap that the robot can stand in front of an object and drive up to it.
Remembered objects are obstacles for Nav2 too ([`jgb_rover_costmap`](ros2_ws/src/jgb_rover_costmap/src/objects_layer.cpp), a costmap
layer in C++): most of them are too low for the scans.

## Topics and frames

| topic | type | sim | real robot |
|-------|------|-----|------------|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | teleop / scripts | same |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` (wheels + arm) | wheels: same; arm: `arm_stowed_state.py` until there is a driver |
| `/wheel/odom` | `nav_msgs/Odometry` | `diff_drive_controller` | same |
| `/imu/data_raw` → `/imu/data` | `sensor_msgs/Imu` | Gazebo IMU at the camera, 200 Hz → `imu_bias_calibration` | `/camera/imu` (D435i, `unite_imu_method 2`) → `imu_bias_calibration`; `imu_source:=mpu6050` for a GY-521 on the ESP32 |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF | same |
| `/camera/depth/image_rect_raw`, `/camera/depth/camera_info` | `Image` (32FC1 m in sim, 16UC1 mm real), `CameraInfo` | Gazebo RGB-D via bridge | `realsense2_camera` (`camera_namespace:=''`) |
| `/camera/color/image_raw`, `/camera/color/camera_info` | `Image`, `CameraInfo` | same | `d435_color:=true` |
| `/camera/depth/color/points` | `PointCloud2` | bridge | `realsense2_camera` (if enabled) |
| `/visual_scan` | `LaserScan` | `depth_floor_scan` | same |
| `/map` | `OccupancyGrid` | `slam_toolbox` | same |
| `/scan_raw` → `/scan` | `LaserScan` | Gazebo lidar → `scan_self_filter` | `sllidar_ros2` → `scan_self_filter` |
| `/arm_controller/follow_joint_trajectory`, `/gripper_controller/gripper_cmd` | actions | `gz_ros2_control` | arm driver ([options](docs/arm_real_options.md)) |
| `/ground_truth/odom`, `/clock` | | Gazebo | (none) |

```
map ─[slam_toolbox]─▶ odom ─[EKF]─▶ base_footprint ─▶ base_link (z 0.0435)
base_link ─▶ left/right_wheel_link, caster_front/rear_link, imu_link, temp_sensor_link
base_link ─▶ camera_link ─▶ camera_optical_frame
          (sim) camera_link ─▶ camera_depth_frame ─▶ camera_depth_optical_frame, camera_color_frame ─▶ …_optical_frame
          (real) the same optical frames come from realsense2_camera
base_link ─▶ arm_base_link ─▶ arm_shoulder_link ─▶ … ─▶ arm_gripper_link ─▶ arm_gripper_frame_link, arm_moving_jaw…
base_link ─▶ laser_link                                         (not with lidar:=none)
base_footprint ─▶ visual_scan_link
```

The ground truth is a topic only, never on `/tf`. `diff_drive_controller` has
`enable_odom_tf: false`; the EKF owns `odom → base_footprint`.

## Configuration

- **`robot_spec.yaml`** is the single source of truth. The xacro reads it with
  `xacro.load_yaml`. Parameter files contain `$(spec key)` placeholders that
  `jgb_rover_control.spec_params.render()` fills in at launch. Keys the kit spec does not have are
  marked `# repo-only:` with the file that reads them.
- **`jgb_rover_description/config/sim_assumptions.yaml`** holds the values the simulation needs
  that are not in the spec, each with its reason:
  - sphere wheels: a 40 mm cylinder touches at its edges in DART;
  - gearbox damping;
  - the injected radius error;
  - caster links without inertia.
- **Drive (`controllers.yaml`):** separation, radius and limits come from the spec.
  `velocity_rolling_window_size: 2`, so the EKF doesn't lag.
- **Arm (`controllers.yaml`):** `arm_controller` gets position commands and position + velocity
  state, with `goal_time` 2 s. `gripper_controller` is a GripperActionController with
  `allow_stalling`.
- **EKF (`ekf.yaml`):** `two_d_mode`, 50 Hz, wheel vx / vy / vyaw plus IMU vyaw.
- **IMU bias (`imu_bias_calibration.yaml`):** 3 s average at standstill, then zero-velocity
  updates.
- **Depth floor scan (`depth_floor_scan.yaml`):** points between the floor and the robot's height
  become obstacles; the stowed arm reaches 0.412 m. It accepts 32FC1 (m) and 16UC1 (mm).
- **SLAM (`slam_toolbox.yaml`):** `online_async`, 0.03 m. With the lidar, `slam_toolbox_lidar.yaml` is
  loaded on top and scan matching is on. **With the camera scan, matching is off**: on that narrow
  scan it produced false matches.

## Measured results

Headless Gazebo runs on this PC (RTX 3060). Plots, maps and JSON are in `results/hw_v2/` and
`results/arm/`.

| check | result |
|-------|--------|
| `check_spec_frames.py` | **31/31 PASS** (1 mm / 0.1°); 32/32 with each `lidar:=` model |
| `check_urdf`, `check_alignment.py` | pass, 0 warnings; base_link visual vs collision 0.0 mm |
| `check_spawn.py` (arm on) | 4 contacts at 0.00 mm, jitter 0 |
| `drive_test.py` | 1 m straight: 1.0020 vs 1.0020 m (0.00 %); 360° spin: yaw error 0.00° |
| `eval_odometry.py --check nominal` | **PASS**: EKF 0.18 cm RMSE / −0.08° final yaw (wheel-only 0.02 cm / −0.00°; limits +1 cm / +1°) |
| `eval_odometry.py --check injected` (left wheel 1.5 % small) | **PASS**: EKF 0.65 cm / −0.23° vs wheel-only 36.0 cm / −50.8° |
| `waypoint_tour.py` + `eval_map.py` | **1.9 cm RMS** wall error (median 1.0 cm, p90 3.0 cm; 2.6 cm unaligned), 0.0 % false walls, 86 % of explored walls covered (target < 10 cm: PASS) |
| sensor rates | `/imu/data` 196 Hz (IMU at the camera), depth 14.3 Hz, `/visual_scan` 7.5 Hz (1.9 ms per frame), `/odometry/filtered` 49 Hz |
| `arm_pose_test.py` | **PASS**: stowed → front_pick → stowed in 3.02–3.04 s each, final joint error ≤ 0.04°; gripper 0.999 / 0.001 rad |
| `moveit_cycle_test.py --cycles 10` | **PASS: 20/20** moves, planning 0.055 s mean / 0.078 s max, trajectory 2.44 s, minimum clearance to the D435 + bracket **32.5 mm** (MoveIt padding 15 mm; static: stowed 48 mm, front_pick 39 mm) |
| lidar `ld19` | `/scan` 9.6 Hz, 450 beams, frame `laser_link`, 0.02–12 m. Nearest hit 0.04 m: the robot's own body in front of the seat (the spec expects ~246° clear, centred on the back), so mask that sector before using `/scan` for SLAM |

**With the RPLIDAR C1 and camera mount v2** (Dec 24, `results/lidar_c1/`; the rows above are from before):

| check | result |
|-------|--------|
| `check_spec_frames.py lidar:=rplidar_c1` | **32/32 PASS** |
| `/scan` | 110° masked (robot's own body), ~250° clear, frame `laser_link` |
| tour + `eval_map.py`, lidar SLAM (default) | **2.2 cm RMS** wall error, 0.0 % false walls, **96 %** of explored walls covered |
| same, `slam_source:=camera` | **1.9 cm RMS**, 0.0 % false walls, 85 % covered |
| `moveit_cycle_test.py --cycles 10` | **20/20**, minimum clearance to the D435 + bracket **21.7 mm** (was 32.5: the camera is 15 mm further forward); static front_pick 24 mm |
| `drive_test.py` | PASS, 0.00 % / 0.00° |

![odometry, left wheel 1.5 % small](results/hw_v2/eval_odometry_hw_v2_mismatch.png)
*Left wheel 1.5 % smaller: wheel odometry (orange) ends 51° off; the EKF with the D435i-position
gyro (green) stays on the ground truth (black).*

<p align="center"><img src="results/hw_v2/map_overlay.png" width="70%" alt="map vs true geometry"></p>
<p align="center"><em>Map from the D435 depth scan after the tour vs the true geometry (green = within 5 cm).
Better than the webcam build (3.5 cm): the depth image measures range directly instead of assuming a flat floor.</em></p>

The wheel odometry in the simulation does not slip, so without injected errors it is exact; the EKF's
remaining error is the gyro bias left after the 3 s calibration. The real D435i gyro has its own bias
and noise: re-check on the robot with `out_and_back.py`.

### Before hardware v2 (webcam build, `results/phase3`, `results/phase4`, `results/temperature`)

Kept for comparison; the webcam and the monocular floor scan are gone from the robot.
- **Odometry fusion**, same course:
  - 1.5 % smaller left wheel: EKF 0.66 cm / −0.15° (wheel-only 36 cm / −51°);
  - no injection: EKF 0.43 cm / −0.47°;
  - slip patches: the gyro keeps the heading (+0.5° vs +4.2°).
- **Visual floor scan:** median error 1.8–4.4 cm. The map after the tour was 3.5 cm RMS wall error
  with 96 % coverage (10.6 cm with scan matching on).
- **Temperature heatmap:** 0.29 °C RMS over 19.6 m².

## Sim to real

The real robot's ESP32 board ([`firmware/esp32`](firmware/esp32/README.md)) drives the motors,
reads the encoders and closes the wheel speed loop. The Teensy 4.1 firmware is still in
`firmware/teensy41`. The board talks to the laptop (later the Pi) over USB; the computer runs
ROS 2. Steps: **[`QUICKSTART_REAL_ROBOT.md`](QUICKSTART_REAL_ROBOT.md)**.

| simulation | real robot |
|------------|------------|
| Gazebo, `ros_gz_bridge`, `/clock` | real world, `use_sim_time:=false` everywhere |
| `gz_ros2_control/GazeboSimSystem` (wheels) | `jgb_rover_hardware/JgbRoverSystem` (`sim_gazebo:=false`): wheel velocities out, encoder positions and velocities in, 100 Hz; settings in `jgb_rover_description/config/real_hardware.yaml` (ESP32, `/dev/jgb_rover_mcu` → `/dev/ttyUSB0`, 921600 baud) |
| Gazebo IMU at the camera | D435i IMU `/camera/imu` (gyro 200 Hz, accel 250 Hz, united) → `imu_bias_calibration` |
| Gazebo RGB-D | `realsense2_camera`, `camera_name:=camera`, `camera_namespace:=''` (so the topics are `/camera/depth/…` as in sim) |
| `gz_ros2_control` arm + controllers | `jgb_rover_hardware/So101System` with `arm_driver:=on`, LeRobot calibration ([why our own](docs/arm_real_options.md)); not run on the real arm yet. Default `none`: `arm_stowed_state.py` publishes the stowed pose |
| `/ground_truth/odom` | (none) |
| Gazebo lidar | `sllidar_ros2` on `/dev/rplidar`, 460800 baud; without that port the launch warns and SLAM uses the camera |

Unchanged on the real robot: `robot_state_publisher` + URDF, `imu_bias_calibration`, EKF,
`depth_floor_scan`, `slam_toolbox`, all controllers, all topic and frame names.

```bash
ros2 launch jgb_rover_bringup bringup_real.launch.py camera:=false      # wheels + D435i IMU + EKF
ros2 launch jgb_rover_bringup bringup_real.launch.py                    # + depth scan + lidar + SLAM
```

| argument | default | meaning |
|----------|---------|---------|
| `serial_port` | `real_hardware.yaml` | board device (`/dev/jgb_rover_mcu`, falls back to `/dev/ttyUSB0`) |
| `camera` | `true` | D435 depth + `depth_floor_scan` |
| `lidar`, `lidar_port` | `rplidar_c1`, `/dev/rplidar` | RPLIDAR C1; `none` = without |
| `imu_source` | `d435i` | `mpu6050`: GY-521 on the ESP32 (D32/D33) via `imu_sensor_broadcaster` |
| `d435_depth_profile`, `d435_color`, `d435_color_profile` | `640x480x15`, `false` | RealSense streams |
| `arm` | `true` | arm in the URDF |
| `arm_driver` | `none` | `read_only`: measured joints, motors untouched; `on`: holds its pose, arm + gripper controllers |
| `camera_pitch`, `slow`, `slam`, `slam_source`, `slam_scan_matching`, `aruco`, `ekf_imu_accel`, `rviz` | | as in the simulation; `slow` uses `drive.slow_limits` |

The hardware interface fails if the board does not answer within 3 s. Once running, it survives a
board reset or a replug: the motors stop meanwhile and the wheel angles stay continuous.

## Measure on the robot

From `robot_spec.yaml` (`to_measure:`; printed at every launch):

- `mass_properties.breakdown_kg.electronics_ESTIMATE`: weigh the laptop/Pi mount, ESP32, drivers and
  wiring, and note where they sit.
- `drive.wheel_mass_estimate`: weigh one wheel.
- `drive.wheel_radius`: effective rolling radius (`out_and_back.py --straight-only`); then the
  wheel separation (spin 10 turns).
- The lidar's direction (`lidar.models.rplidar_c1.yaw`): see the RPLIDAR C1 section of the quick start.
- When fitted: the temperature sensor's position.
- The camera pitch, if a wedge is added (`camera_pitch`). Then re-check the EKF covariances.

## Repository layout

```
robot_spec.yaml                 single source of truth (kit spec + repo-only keys)
meshes/                         kit meshes (base_footprint unless noted)
docs/                           hw_v2_plan.md, wiring_v2.png/.svg, arm_real_options.md
firmware/                       protocol/, common/, esp32/ (used), teensy41/, rp2040/, pintest/, tools/ (rover_cli, fake_board), test/
learning/detector               training of the object network (PyTorch, separate environment)
results/hw_v2, results/arm      hardware v2 evaluations; results/lidar_c1: with the C1 + camera mount v2; results/phase3, phase4, temperature: webcam build
ros2_ws/src/
  jgb_rover_description/        urdf/ (jgb_rover, so101 macro, gazebo, ros2_control), meshes/, third_party/so101/,
                                config/ (sim_assumptions, real_hardware), scripts/ (check_spec_frames, check_alignment, so101_urdf_to_xacro)
  jgb_rover_gazebo/             worlds, models, config/bridge.yaml, launch/sim.launch.py, check_spawn
  jgb_rover_control/            config/controllers.yaml (wheels, arm, gripper), controllers_real.yaml, spec_params.py
  jgb_rover_hardware/           ros2_control plugin JgbRoverSystem (ESP32 / Teensy over USB), tests
  jgb_rover_localization/       imu_bias_calibration, config/ekf.yaml
  jgb_rover_perception/         depth_floor_scan (default), visual_floor_scan, aruco_detector
  jgb_rover_temperature/        mcp9808_driver, sim_mcp9808, temperature_mapper (sensor not fitted)
  jgb_rover_navigation/         Nav2 config + launch, footprint, cmd_vel_gate, nav_goals_test, nav_safety_test
  jgb_rover_objects/            object_detector (depth or learned), object_memory, object models, dataset generator, evaluation
  jgb_rover_manipulation/       closed-form IK for the 5-joint arm, clearance checks, reachability study
  jgb_rover_interfaces/         actions PickObject, PlaceObject
  jgb_rover_tasks/              pick and place (approach, grasp, grasp check, tray), manipulation_server, pick_test, tidy_test
  jgb_rover_costmap/            C++ Nav2 costmap layer: remembered objects are obstacles
  jgb_rover_tidy/               C++ behaviour tree for the whole job, tidy.launch.py
  jgb_rover_moveit_config/      SRDF xacro, kinematics, controllers, move_group.launch.py, gen_disabled_collisions, moveit_cycle_test
  jgb_rover_bringup/            bringup_sim / bringup_real launch, slam config, scripts (tests, evaluation, arm_pose_test, render_robot)
```

## Licence

[MIT](LICENSE). Files from other projects are listed in [`THIRD_PARTY.md`](THIRD_PARTY.md).

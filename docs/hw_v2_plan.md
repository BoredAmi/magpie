# Hardware v2: plan and status

Source of truth: the kit's `robot_spec.yaml`, `CHANGES.md` and meshes (copied into the repo root
`robot_spec.yaml` and `meshes/`). This repo was started from a copy of `mobile` (HEAD `5b61a84`);
package, topic and frame names are unchanged (`jgb_rover_*`). The robot name is `arm_rover`.

## What changed on the robot

| | v1 (mobile repo) | v2 (this repo) |
|---|---|---|
| body | printed chassis | body 7.5 mm higher, deck on legs, motors mounted the other way up (bracket on the base underside) |
| camera | USB webcam on a 9b mount | **RealSense D435i** hanging under the deck front, level, glass at x = 0.135 m (mount v2, Dec 24; v1: 0.120) |
| IMU | GY-521 (MPU6050) on the Teensy | **D435i built-in IMU** (`/camera/imu`, 200 Hz); GY-521 optional, not fitted |
| arm | none | **SO-101** follower on an adapter on the deck (prefix `arm_`) |
| lidar | none | **RPLIDAR C1** on the rear seat + plate (`/scan`, SLAM) |
| MCU | Teensy 4.1 | **ESP32 DevKit (ESP32-WROOM-32)** over USB-UART, 921600 baud (`firmware/esp32`) |
| temperature | MCP9808 on the Pi | **not fitted** for now (sim: `temperature:=true`) |
| breadboard | on the deck | removed (the arm adapter plugs into its pocket) |
| computer | Raspberry Pi 4 | laptop for now (only a USB-C cable for the D435i), Pi 4 later |

Wiring: [`wiring_v2.png`](wiring_v2.png). Real-robot steps: [`../QUICKSTART_REAL_ROBOT.md`](../QUICKSTART_REAL_ROBOT.md).

## Phases (PROMPT.md) and status

| phase | content | status |
|---|---|---|
| 0 | this plan | done |
| 1 | spec + meshes; `to_measure:` list printed as WARN lines at launch | done |
| 2 | URDF: body, D435 (`camera_link` + sim optical frames), IMU at the camera, temp sensor, SO-101 xacro macro (`so101_urdf_to_xacro.py`, upstream commit 141aea7), lidar option; `check_spec_frames.py` | done: 31/31 PASS (32/32 with each lidar) |
| 3 | Gazebo: RGB-D camera + bridge, `depth_floor_scan` default, arm `ros2_control` + `arm_controller` / `gripper_controller`, `arm_pose_test.py`; `check_spawn`, `eval_odometry`, `eval_map` re-run | done, numbers below |
| 4 | MoveIt 2 `jgb_rover_moveit_config`: groups `arm` / `gripper`, named poses from the spec, 15 mm padding on the D435 + bracket box, 10× plan/execute test | done, numbers below |
| 5 | `bringup_real`: D435i (`camera_namespace:=''`), arm held at `stowed` (no driver yet), ESP32; `docs/arm_real_options.md`; README, QUICKSTART | done in code; **not run on the robot yet** |

## Checks (simulation, this PC)

Filled in from `results/hw_v2/` and `results/arm/`:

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

## Still to do on the real robot

- RPLIDAR C1: mount, new udev rule, direction check (QUICKSTART, RPLIDAR C1).
- Numbers with the C1 and camera mount v2: README "Measured results", `results/lidar_c1/`.

- Flash the ESP32, `rover_cli.py info` / `check` (encoder direction may need flipping), first drive.
- `sudo apt install ros-humble-realsense2-camera`; check `/camera/imu` ~200 Hz and `/camera/depth/image_rect_raw`.
- TO MEASURE (`robot_spec.yaml` `to_measure:`): electronics mass and position, wheel mass, effective
  wheel radius (`out_and_back.py --straight-only`).
- Arm driver: see [`arm_real_options.md`](arm_real_options.md).

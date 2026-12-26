# Driving the real SO-101 from ROS 2: options

**Status:** the real arm has no ROS driver yet. `bringup_real.launch.py arm:=true` publishes the arm
joints at the `stowed` pose (`arm_stowed_state.py`) so TF is complete. Today the arm moves through
the LeRobot twin in a separate LeRobot + MuJoCo project over its own USB bus adapter.

**Goal:** the real robot exposes the same interface as the simulation, so MoveIt and our scripts work
unchanged:

| | sim (now) | real (target) |
|---|---|---|
| arm joints | `arm_shoulder_pan … arm_wrist_roll`, `arm_gripper` | same names |
| hardware | `gz_ros2_control/GazeboSimSystem` in `<ros2_control name="so101_arm">` | a Feetech plugin in the same block |
| interfaces | command `position`; state `position`, `velocity` | same |
| controllers | `arm_controller` (JointTrajectoryController), `gripper_controller` (GripperActionController) | unchanged (`controllers.yaml`) |
| MoveIt | `jgb_rover_moveit_config` → `/arm_controller/follow_joint_trajectory` | unchanged |

Constraints: ROS 2 **Humble** (Ubuntu 22.04), 6 × ST-3215-C018 at 12 V on one Feetech bus adapter,
URDF `so101_new_calib` (commit 141aea7). The real arm is calibrated with LeRobot.

## Candidates (checked on GitHub, Dec 2026)

| repo | what | ROS 2 distro (as stated) | licence | interfaces / calibration | fit |
|---|---|---|---|---|---|
| [adityakamath/sts_hardware_interface](https://github.com/adityakamath/sts_hardware_interface) | generic ros2_control `SystemInterface` for Feetech STS (STS3215 named), C++, vendored SCServo_Linux | CI on Jazzy, Kilted, Lyrical; **Humble not stated** | Apache-2.0 | command position / velocity / PWM; state position, velocity, load, voltage, temperature, current; own per-joint limits, **no LeRobot calibration import** | best match for our `<ros2_control>` block; Humble build is the risk |
| [JafarAbdi/feetech_ros2_driver](https://github.com/JafarAbdi/feetech_ros2_driver) | ros2_control hardware interface for Feetech, C++ | not stated in the README (index.ros.org lists Jazzy / Lyrical) | BSD-3-Clause | details in its `doc/user.md` (not read yet) | used by [legalaspro/so101-ros-physical-ai](https://github.com/legalaspro/so101-ros-physical-ai) (Jazzy) with LeRobot-style `homing_offset`, `range_min`, `range_max` per joint |
| [adoodevv/so101_ros2](https://github.com/adoodevv/so101_ros2) | full SO-101 stack incl. `so101_hardware` ros2_control plugin | Jazzy (Ubuntu 24.04) | BSD-3-Clause | **reads the LeRobot calibration JSON** and refuses to start on a mismatch | good reference for calibration handling; Jazzy |
| [nimiCurtis/so101_ros2](https://github.com/nimiCurtis/so101_ros2) | LeRobot ⇄ ROS 2 bridge nodes, teleop, recording | **Humble** (stated) | MIT | loads LeRobot calibration JSON; interfaces not stated | works on Humble today, but needs a LeRobot **fork** in a conda env; it is a bridge, not a ros2_control plugin |
| [AgRoboticsResearch/Lerobot_ros2](https://github.com/AgRoboticsResearch/Lerobot_ros2) | motor bridge node (`/so101_follower/joint_states`, `/joint_commands`) + `topic_based_ros2_control` | **Humble or later** (stated) | MIT | own calibration tool (`so101_calibration.yaml`), not LeRobot's | Humble-ready topic bridge; plugs into ros2_control through topic_based_ros2_control |

Stars at the time of checking: 20, 48, 22, 56, 52 (and 139 for legalaspro).

## Decision (Dec 2026): own driver, `jgb_rover_hardware/So101System`

Reading the two best candidates changed the plan below, which is kept for reference:

- **`sts_hardware_interface` (8aba701) does not build on Humble:** it needs CMake 3.28, C++23 and the newer
  `HardwareComponentInterfaceParams` API.
- **`feetech_ros2_driver` (34ceab6) could build, but does not fit this arm:** it enables torque in `on_init`, before
  reading the pose; it takes tick 2048 as zero, while LeRobot's zero is the middle of the calibrated range (up to 8 deg
  apart on this arm); and it reads negative speeds as large positive ones.

Our driver ([`so101_arm.hpp`](../ros2_ws/src/jgb_rover_hardware/include/jgb_rover_hardware/so101_arm.hpp)) reads the
LeRobot calibration file, never writes the servos' EPROM, refuses to start when servo and file disagree, enables torque
only with the goal at the present pose, limits speed and range, and runs the bus in its own thread so the wheels are not
delayed. **Tested only against simulated servos so far** (`test/test_so101_arm.py`, `test/fake_so101.py`).

## Earlier recommendation

1. **First try `sts_hardware_interface` on Humble.** Put it in place of `GazeboSimSystem` in the
   `so101_arm` block of `ros2_control.xacro` when `sim_gazebo:=false`. Everything above it stays as it
   is: controllers, MoveIt, our scripts. Work to do:
   - build it on Humble. Check `on_init` / `export_*_interfaces`: the newer distros changed the
     hardware component API, so a small patch may be needed;
   - set the bus port (udev symlink, e.g. `/dev/so101_bus`) and the servo IDs 1–6;
   - **calibration:** turn the LeRobot calibration JSON (`homing_offset`, `range_min/max` per motor)
     into the plugin's per-joint offset and limits, so that URDF zero matches the servo position.
     adoodevv's and legalaspro's code show how. Check by putting the arm in `stowed` and comparing
     `/joint_states` with `robot_spec.yaml` (±2°).
2. **If the Humble build is a fight:** use AgRoboticsResearch/Lerobot_ros2's bridge with
   `topic_based_ros2_control`. It's Humble-ready and our controllers stay. Its calibration file
   replaces LeRobot's.
3. **Not recommended here:** the LeRobot fork bridge (nimiCurtis), because of the conda env plus the
   fork on the Pi. The Jazzy-only full stacks would mean a second URDF and second controllers next
   to ours.
4. **Writing our own** (a `jgb_rover_hardware`-style C++ plugin on the Feetech protocol): only if 1 and
   2 fail. The bus protocol is simple, but calibration, torque enable, and error handling are the work
   the plugins above already do.

## Safety, whichever option

- 12 V bus through its own 5 A fuse and a regulator (see `docs/wiring_v2.png`). Don't move the arm
  while the battery is on the charger (14.4 V).
- Torque on only after `/joint_states` matches the real pose (no jump at start-up).
- Start with `max_velocity_scaling` from `robot_spec.yaml` (`arm_so101.planning`, 0.5) and the
  15 mm padding on the D435 bracket that MoveIt already uses.

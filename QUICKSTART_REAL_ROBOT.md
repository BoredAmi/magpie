# Real robot quick start

From a bare ESP32 DevKit (ESP32-WROOM-32 / "ESP32-D", e.g. HW-394) to driving the robot with the keyboard.
ESP32 details are in [`firmware/esp32/README.md`](firmware/esp32/README.md); the protocol, the bench tool and
the tuning steps are explained in [`firmware/teensy41/README.md`](firmware/teensy41/README.md) (the same for
both boards). Main [README](README.md#sim-to-real).

**Safety: lift the robot so the wheels are off the ground until step 6.**

---

## 1. Wire it

Full diagram (power, ESP32, laptop / Pi, sensors, arm): [`docs/wiring_v2.png`](docs/wiring_v2.png). The pins are fixed
by the firmware: don't move them.

| ESP32 board label (GPIO) | goes to |
|----------------|---------|
| RX2 (16), TX2 (17) | left encoder A, B |
| D18 (18), D19 (19) | right encoder A, B |
| 3V3, GND | both encoders VCC, GND (**3.3 V, never 5 V**) |
| D4 (4), D5 (5) | left module RPWM, LPWM |
| D15 (15), D2 (2) | right module RPWM, LPWM (the on-board LED flickers with this PWM: fine) |
| D23 (23) | R_EN + L_EN of **both** BTS7960 modules, plus a 10 kΩ resistor to GND |
| 3V3 | VCC of both modules |
| GND | GND of both modules and battery − |
| D32 (32), D33 (33) | optional GY-521 SDA, SCL (not fitted) |
| TX0, RX0 | nothing (that is the USB link) |

GPIO 2, 5 and 15 are strapping pins: they are outputs here, which is fine, but never put an input on them.

BTS7960 modules: B+ / B− to the 12 V battery, M+ / M− to the motor. Leave R_IS / L_IS unconnected.
**GY-521: not needed.** The D435i's own IMU is used (`bringup_real.launch.py imu_source:=d435i`, the default),
so you can skip the GY-521 and D32/D33. `rover_cli.py info` then shows IMU `0x00`; that is expected and
the motors work normally. To use a GY-521 anyway: mount it flat, X arrow forward, on the base floor front bay,
put its position in `robot_spec.yaml` `imu`, and launch with `imu_source:=mpu6050`.

## 2. Install (once)

```bash
# firmware build tool (downloads the ESP32 toolchain itself) + bench tool dependency
python3 -m pip install --user platformio
sudo apt install python3-serial

# ROS packages for the real robot
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-realsense2-camera
# the D435i IMU is part of the drive stack (gyro for the EKF), so realsense2_camera is needed even with camera:=false

# RPLIDAR C1 driver (not in apt with C1 support), at the version this was built with
git clone https://github.com/Slamtec/sllidar_ros2.git ros2_ws/src/sllidar_ros2
git -C ros2_ws/src/sllidar_ros2 checkout 34300099fadfc772965962dec837bf436706188f

# stable device names /dev/jgb_rover_mcu (ESP32) and /dev/rplidar (C1) + serial port permission
# (installed the rule before the lidar came? copy it again: the old one gave the lidar the ESP32's name)
sudo cp firmware/esp32/99-jgb-rover-esp32.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout $USER     # then log out and back in
# CH340 board and no /dev/ttyUSB0 appears? Ubuntu's brltty grabbed it: sudo apt remove brltty
```

## 3. Build and flash the firmware

Plug the ESP32 into the laptop with a **data** USB cable, then:

```bash
cd firmware/esp32
pio run -t upload       # builds and flashes; if it hangs at "Connecting...", hold BOOT until it starts
```

The board restarts. There is no status LED (D2 drives the motor). It talks at **921600 baud** on
`/dev/ttyUSB0` (`/dev/jgb_rover_mcu` with the udev rule); `real_hardware.yaml` is already set to that.
Opening the port resets the board; the tools wait for it. If an upload fails with a boot-mode error,
unplug the wire on D2 and try again.

## 4. Test the board (no ROS)

Run from the repository root. Every command reads `ros2_ws/src/jgb_rover_description/config/real_hardware.yaml`.

```bash
firmware/tools/rover_cli.py info     # firmware version, IMU found? (WHO_AM_I not 0x00)
firmware/tools/rover_cli.py imu      # robot still: accel z must be about +9.81
firmware/tools/rover_cli.py check    # spins each wheel, asks if it went forward, says what to flip
firmware/tools/rover_cli.py vel 3 3  # both wheels at 3 rad/s: "vel" should settle at 3.00
```

If `check` says to flip something, change `invert_*` under `wiring:` in `real_hardware.yaml` and run
`check` again until it says **directions OK**.

## 5. Build the ROS workspace

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
colcon build --symlink-install
source install/setup.bash
```

Rebuild after editing `real_hardware.yaml` or `robot_spec.yaml`.

## 6. First drive test: 1 m out and back

Put the robot on the floor with about 1.5 m of free space in front. Put a piece of tape on the
floor at the middle between the two drive wheels, and one in front of the robot, so you can see
where it started. Terminal 1 (drive stack only, no camera):

```bash
ros2 launch jgb_rover_bringup bringup_real.launch.py camera:=false
```

**Do not touch the robot for 3 s** (the gyro calibrates). You should see `MCU board configured`.

Terminal 2:

```bash
source ros2_ws/install/setup.bash
ros2 run jgb_rover_bringup out_and_back.py
```

It waits for the gyro calibration and asks before moving. Then it drives 1 m out, turns 180°,
drives 1 m back and turns 180° again, at 0.15 m/s. **Ctrl-C stops it at any moment.** It also
stops on its own if a move takes too long (wheel stuck, link lost).

What to look at:

- **Your tape marks.** It should end within a few cm and a few degrees of where it started.
  That gap is the real error of the whole chain: encoders, gyro, EKF and controller.
- **TURNS line.** It compares the wheel-odometry angle with the gyro. Above 2 % it suggests a
  corrected `drive.wheel_separation` for `robot_spec.yaml`.
- **Wheel radius.** Run `out_and_back.py --straight-only`, measure the distance driven with a tape
  and type it in. It prints the effective `drive.wheel_radius` (the spec expects about 0.042 m
  instead of the nominal 0.0435 m).

After editing `robot_spec.yaml`, rebuild (step 5) and run the test again. Options: `--distance`,
`--speed`, `--turn-rate`, `--yes` (no question before driving).

## 7. Drive by keyboard

With the launch from step 6 still running:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

Keys `i` forward, `,` back, `j` / `l` turn, `k` stop. Hold the key: the robot stops 0.5 s after the
last command.

Check that everything runs:

```bash
ros2 topic hz /imu/data_raw          # ~100 Hz
ros2 topic hz /wheel/odom            # ~50 Hz
ros2 topic echo /odometry/filtered --field pose.pose.position   # changes as you drive
```

With the camera: drop `camera:=false` to also get the depth floor scan and the SLAM map (next section).

### RealSense D435

The D435 hangs under the deck front on its printed bracket (2 x M3 from the deck top), level, front glass
15 mm in front of the body (mount v2, part 13). Plug it into a **blue USB 3 port** of the Pi. Then

```bash
rs-enumerate-devices | head -5                      # the D435 is listed (USB 3.x)
ros2 launch jgb_rover_bringup bringup_real.launch.py
ros2 topic list | grep camera                       # must be /camera/depth/... (not /camera/camera/...)
ros2 topic hz /camera/depth/image_rect_raw          # ~15 Hz
ros2 topic hz /visual_scan                          # ~10 Hz, from depth_floor_scan
```

The depth image becomes `/visual_scan` (obstacles 3-30 cm above the floor, 0.15-2.5 m), the same topic SLAM
uses in the simulation. The floor is visible from ~0.32 m in front of the lens. Camera pose: `camera_d435` in
`robot_spec.yaml` (from CAD: camera_link at x 0.131, z 0.1775 m).

### RPLIDAR C1

**Mounting.** Seat (part 10R) on the rear caster's two outer bolts, plate (part 14) on the seat, lidar on the
plate with 4 x M2.5 from below, screw heads in the plate's recesses. **Use M2.5 x 6 mm**: 3 mm of plate + 3 mm
of thread. The C1 allows at most 4 mm of thread; longer screws damage it.

**Plug it in** with its USB adapter and check both names. They must point to different ports:

```bash
ls -l /dev/rplidar /dev/jgb_rover_mcu
ros2 launch jgb_rover_bringup bringup_real.launch.py rviz:=true
ros2 topic hz /scan                                 # ~10 Hz
```

**Check the direction (once).** The model assumes the lidar's cable points to the robot's **front**. Stand
1 m behind the robot: in RViz your legs must show up behind it. If they show up in front, set
`lidar.models.rplidar_c1.yaw: 3.14159` in `robot_spec.yaml` and rebuild. A wrong direction also makes
`/scan` keep hits on the robot, and the map comes out wrong.

The C1 cannot see forward (battery and deck legs); the camera covers the front. SLAM uses the lidar by itself
as soon as `/dev/rplidar` exists; `slam_source:=camera` or `lidar:=none` goes back to the camera.

### SO-101 arm

No ROS driver for the arm yet: the launch publishes its joints at the stowed pose so TF and RViz show it
(`arm:=false` leaves it out). To move the real arm now, use the LeRobot twin in `~/personal_projects/so101`
with the bus adapter on the Pi's USB. **Don't move the arm while charging** (bus voltage).

---

## When something does not work

| symptom | fix |
|---------|-----|
| no `/dev/ttyUSB0` or `/dev/jgb_rover_mcu` | charge-only USB cable; CH340 grabbed by `brltty` (`sudo apt remove brltty`); `dmesg \| tail` shows what happened |
| upload hangs at "Connecting..." | hold BOOT until it starts; if it still fails, unplug the wire on D2 |
| `Permission denied` on the port | `dialout` group: log out and in after `usermod` |
| `board did not answer` / `no handshake` | another program has the port open (close `rover_cli.py monitor`), or firmware not flashed |
| `/dev/jgb_rover_mcu` points to the lidar, or `/dev/rplidar` is missing | old udev rule: repeat the `udev` lines of step 2, then replug both |
| IMU `0x00` in `rover_cli.py info` | expected without a GY-521 (D435i IMU used). With `imu_source:=mpu6050`: GY-521 SDA D32, SCL D33, VCC 3V3, AD0 to GND |
| `/imu/data` silent with the D435i | `ros2 topic hz /camera/imu` (~200 Hz)? D435i on a USB 3 port, not a plain D435 (no IMU) |
| encoder `did not count` | encoder power (3.3V + GND) and A/B wires (left RX2/TX2 = 16/17, right D18/D19) |
| wheel never turns | D23 to all four EN pins, battery on B+ / B−, module VCC at 3.3V |
| wheel turns the wrong way | `rover_cli.py check`, then fix `invert_*` in `real_hardware.yaml` |
| robot stops after a moment | keep the teleop key pressed (commands time out after 0.5 s) |
| `out_and_back.py` says `STOPPED: motion did not finish in time` | wheel blocked or not turning: check with `rover_cli.py vel 3 3`; if the robot crawls, raise `deadband_duty` |
| speed wobbles or is slow to react | tune `wheel_controller` with `rover_cli.py step 6 --plot` (see the firmware README) |
| `/imu/data` silent | the robot moved during the first 3 s: keep it still, it retries |

Try without hardware: `firmware/tools/fake_board.py` prints a port like `/dev/pts/5`; use it as
`--port /dev/pts/5` for `rover_cli.py` or `serial_port:=/dev/pts/5` for the launch file.

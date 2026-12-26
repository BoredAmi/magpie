# Where can the arm pick things up?

**Stop with the object at x = 0.19 m, y = 0 (base_footprint), within 2 cm. Gripper within 10° of vertical.**
Geometry only: no gravity sag, no motion planning, not yet tried on the robot. Camera tilted 25° down.

![reachability](reachability.png)

| object height | best x (y = 0) | tolerance, every object direction | same, 10 mm clear of the rover |
|---|---|---|---|
| 1 cm | - | not reliable: fingertips have to be almost on the floor | - |
| 2 cm | 0.19 m | ± 2.2 cm | ± 0.7 cm (at 0.195 m) |
| 3 cm | 0.20 m | ± 3.2 cm | ± 2.7 cm |
| 5 cm | 0.21 m | ± 4.2 cm | ± 3.7 cm |

- The tilt must be chosen per grasp: no single tilt works for a 2 cm object in every direction. Mostly 0-5°; -5°
  (fingers pointing back) and a retreat along the gripper when the object lies across the robot. 30° works
  only for some 2-5 cm objects; 45° and 60° never, because shoulder_lift runs into its limit.
- The space is squeezed between the D435 (too close) and the arm's length (too far).
- Beside the wheels also works for objects from 3 cm, at y = ± 0.22-0.24 m (x = 0).

**Floor reach**, closed fingertips 1 mm above the floor, straight ahead:

| | x | from the printed body (x = 0.120) |
|---|---|---|
| 5 mm clear of the rover | 0.135-0.225 m | 1.5-10.5 cm |
| 10 mm clear, 0.03 rad from the joint limits | 0.160-0.203 m | 4-8 cm |

`robot_spec.yaml` used to say 3-12 cm ahead and 0.27 m to the sides; it has been corrected from this table.

**Drop-off tray** (20 cm deep, near wall at x = 0.18 m, 5 cm object released 1 cm above the rim):

| wall height | gripper |
|---|---|
| up to 22 cm | vertical |
| up to 32 cm | tilted 30° |
| up to 48 cm | tilted 80°, the most that works |

The arm does not limit the tray. A low wall (8-10 cm) means a shorter fall; release at x = 0.215-0.265 m.

## How it is checked

- Object: a box 25 mm wide, 40 mm long; jaws open 49 mm. Each grasp needs IK 0.03 rad inside the URDF limits,
  fingertips 3 mm above the floor and 5 mm below the object's top, and a free straight path to a point 6 cm higher.
- Arm: collision meshes as surface points 5 mm apart (clearance can be about 2 mm too high). Rover: the URDF's
  collision boxes, 5 mm clear. The bracket box is larger than the real bracket (90 mm wide, not 60).
- Re-check with 240 random objects 2-5 cm high inside the 2.25 cm circle, points 2.5 mm apart: 240 of 240 work.

Reproduce: `ros2 run jgb_rover_manipulation reachability_study --out results/reachability` (about 3 h of processor time).
`reachability.json` has all numbers and joint angles, `maps.npz` the grids.

# D435i tilt: which wedge angle?

**Choice: 25° down (0.436 rad).** Simulation and geometry only; not yet fitted on the robot.
The camera pivots about its lens (`camera_link`); x is measured from the drive axle.

| tilt | colour camera sees floor (x) | blind drive to the pick point (x = 0.21 m) | scan error, median / p90 | false / missed beams |
|---|---|---|---|---|
| 0° | 0.59 m and beyond | 38 cm | 1.1 / 1.9 cm | 2.4 % / 0.1 % |
| 22° | 0.32-10.3 m | 11 cm | 1.2 / 2.1 cm | 3.2 % / 0.6 % |
| **25°** | **0.30-2.7 m** | **9 cm** | **1.2 / 2.2 cm** | **3.1 % / 1.2 %** |
| 29° | 0.28-1.4 m | 7 cm | 1.3 / 2.2 cm | 3.2 % / 1.8 % |

At 25° compared with the level camera:

| check | level (`results/lidar_c1`) | 25° |
|---|---|---|
| MoveIt stowed ↔ front_pick | 20/20, min. clearance 21.7 mm | 20/20, 21.8 mm |
| map from the camera scan, wall error | 1.9 cm RMS, 85 % covered | 2.0 cm RMS, 89 % covered |

One run per case. Colour range uses the real camera's 42° vertical view. Reproduce with `camera_tilt_study.py`,
`check_visual_scan.py`, `moveit_cycle_test.py --camera-pitch 0.436`, and `camera_pitch:=0.436` on the launch files.

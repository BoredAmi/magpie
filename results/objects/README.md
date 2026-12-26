# Finding small objects on the floor: learning-free baseline

**Simulation only** (Gazebo apartment, camera 25° down). Nothing here has been tried on the real camera yet.
Objects: toy block (3 cm), marker pen (12 x 1.8 cm, lying), ball (4 cm), seven colours, random places at least
12 cm from furniture.

## Detector (`detector.json`)

54 placements, 72 random viewpoints, one picture each. Distances are measured from the camera. "Seen" means that at
least 70 % of the object was visible to the depth camera and it was not cut off by the picture border.

| distance | seen | found | false | position error, median / p90 / max | pen yaw error, median / max (n) |
|---|---|---|---|---|---|
| **0.3-1.5 m** | 82 | 82 (100 %) | 0 | 2.3 / 4.4 / 5.8 mm | 0.9° / 2.8° (28) |
| 0.3-0.6 m | 24 | 24 (100 %) | 0 | 1.6 / 2.7 / 3.2 mm | 0.9° / 1.4° (8) |
| 0.6-0.9 m | 18 | 18 (100 %) | 0 | 2.0 / 3.2 / 3.3 mm | 1.2° / 1.8° (7) |
| 0.9-1.2 m | 14 | 14 (100 %) | 0 | 3.7 / 4.4 / 4.6 mm | 0.9° / 1.3° (2) |
| 1.2-1.5 m | 24 | 24 (100 %) | 0 | 3.4 / 5.1 / 5.8 mm | 0.9° / 2.8° (10) |
| 1.5-1.8 m | 24 | 23 (96 %) | 0 | 5.4 / 7.5 / 9.5 mm | 2.8° / 4.0° (5) |
| 1.8-2.0 m | 6 | 6 (100 %) | 0 | 5.0 / 6.5 / 6.6 mm | 0.6° / 2.7° (3) |

Goal within 1.5 m: precision and recall ≥ 90 %, position error ≤ 1.5 cm. **Reached in simulation.** 45 of the 54
placements were seen within 1.5 m.

- Seeds 1 and 2 were used for development, seed 300 is the table above. An earlier run with seed 100 (54 placements)
  gave recall 98.9 % (88/89) and precision 96.7 % (3 false). Its three false detections, slivers of wall at the
  picture border, led to two more rules, so a new seed was needed.
- The yaw error of the block is measured modulo 90°, that of the pen modulo 180°; a ball has none.

## Object memory (`memory.json`)

The robot drove the route of `waypoint_tour.py` through both rooms with lidar SLAM, two runs with 12 objects each.
"Findable" means seen well from less than 1.5 m for about two seconds.

| run | findable, remembered | false | position error, median / max |
|---|---|---|---|
| seed 200 (`memory.json`) | 10 of 10 (one more was seen from further away) | 0 | 10.0 / 38.4 mm |
| seed 201 (`memory_seed201.json`) | 12 of 12 | 0 | 9.0 / 34.8 mm |

Afterwards two objects per run were taken away and the robot turned once on the spot: all four were forgotten, and no
other object was. The position is measured in the map, so it includes the SLAM error, which is probably the larger
part: single pictures are 2-6 mm off. Drive up and look again before grasping.
An earlier development run (seed 199) lost one object for a while, probably because pens cut off by the picture
border counted as missing; that was changed. In `memory.json` the yaw of blocks was still averaged wrongly; positions are not affected.

## Limits

- The simulated depth noise is 5 mm, independent per pixel. Real stereo depth has smooth errors, holes and
  flying pixels, so expect worse numbers on the robot.
- The simulator uses one 87° wide view for colour and depth. The real colour camera sees only 42° vertically (at most 69°
  across), and depth aligned to it is cropped the same way: fewer objects per picture and floor only between
  about 0.30 m and 2.7 m from the drive axle.
- Only the depth picture decides; colour is passed on for a learned model. Shapes are `elongated` or `compact`,
  not classes.
- The hidden back half is estimated by assuming that an object is as deep as it is high. Wrong for upright bottles.
- Nothing is reported within 2.5 cm of furniture, below 0.8 cm height, or where an object touches the picture border.

## Reproduce

```bash
export IGN_PARTITION=rover_objects        # the same in every terminal
ros2 launch jgb_rover_bringup bringup_sim.launch.py headless:=true headless_rendering:=true rviz:=false \
    camera_pitch:=0.436 slam:=false                                  # slam:=true for the memory
ros2 launch jgb_rover_objects objects.launch.py memory:=false        # memory:=true for the memory
ros2 run jgb_rover_objects eval_detector --seed 300 --scenes 6 --views 12 --out results/objects/detector.json
ros2 run jgb_rover_objects eval_memory --seed 201 --out results/objects/memory_seed201.json
```

Labelled pictures for training (COCO, masks from the true object poses):
`ros2 run jgb_rover_objects generate_dataset --out <folder> --images 50 --seed 1` (with `slam:=false`).

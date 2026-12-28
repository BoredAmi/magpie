# Finding small objects on the floor

**Simulation only** (Gazebo apartment, camera 25° down). Nothing here has been tried on the real camera yet.
Objects: toy block (3 cm), marker pen (12 x 1.8 cm, lying), ball (4 cm), seven colours, random places at least
12 cm from furniture.

There are two detectors, chosen with `segmenter:=depth_cluster|learned`. `depth_cluster` (default) needs no training: it
takes whatever sticks out of the floor in the depth picture. `learned` finds and names the objects in the colour picture
with a small network and uses depth for the position and for a plausibility check. Both share the code that follows.

## Which one is better?

Both got the same stored pictures. The simulated depth camera is much better than a real one, so the depth was also
changed to look like stereo depth: smooth errors that grow with distance, holes and blurred edges
([`stereo_core.py`](../../ros2_ws/src/jgb_rover_objects/jgb_rover_objects/stereo_core.py)). **The size of these errors is
an assumption, not measured on our D435i.**

**Test in a room used for nothing before** (gallery, stone floor, 150 pictures, 197 objects within 1.5 m;
`compare_test_gallery.json`):

| depth | detector | found | false | precision | position error, median / p90 | right name |
|---|---|---|---|---|---|---|
| as simulated | depth, default settings | 196 (99.5 %) | 0 | 100 % | 2.2 / 3.9 mm | - |
| | learned | 187 (94.9 %) | 3 | 98.4 % | 2.3 / 5.5 mm | 92.5 % |
| **stereo-like** | depth, default settings | 149 (75.6 %) | 81 | 64.8 % | 3.6 / 25.6 mm | - |
| | depth, tuned for this | 168 (85.3 %) | 1 | 99.4 % | 3.5 / 16.3 mm | - |
| | **learned** | **186 (94.4 %)** | **4** | **97.9 %** | 4.0 / 13.4 mm | 92.5 % |
| errors doubled | depth, tuned | 124 (62.9 %) | 93 | 57.1 % | 5.3 / 30.2 mm | - |
| | learned | 175 (88.8 %) | 9 | 95.1 % | 6.5 / 20.5 mm | 92.6 % |

- With perfect depth the simple detector is better and twice as fast (45 against 105 ms on a laptop CPU). The more the
  depth looks like that of a real stereo camera, the more the network is ahead.
- Position errors count only objects that were found, within 5 cm of the true place.
- "Tuned" means a minimum height of 16 instead of 8 mm, chosen on the validation pictures.
- In new pictures of the training room the network found 108 of 109 with 1 false, the tuned depth detector 86 with 4 false
  (stereo-like, `compare_test_apartment.json`).

### The first network failed its test

It was trained in the apartment only and tested in a second room with a plank floor (workshop,
`first_network_workshop.json`). With stereo-like depth it found 209 of 220 objects but also reported **37 false ones**
(precision 85 %, goal 90 %). Nearly all were dark gaps between boards, and 21 blocks were called balls.

| change, stereo-like depth, workshop | found | false | right name |
|---|---|---|---|
| first network | 209 of 220 | 37 | 85.2 % |
| + reject anything flat on the floor (80 % of the heights below 5 mm) | 209 | 4 | 85.2 % |
| + trained again with plank floors | 212 | 6 | 88.7 % |

The height check did almost all of the work; training again changed little. In the gallery the first network with the
height check is as good: 186 found, 5 false. Because these changes were made with the workshop pictures, the workshop is
now a validation room and the gallery was built for the final test. The settings and the network were fixed before the
gallery pictures were used, and nothing was changed afterwards.

Training: [`learning/detector`](../../learning/detector/README.md).

![Learned detector in the gallery](learned_gallery.jpg)

*Three gallery pictures with stereo-like depth, chosen because they show many objects. Two typical mistakes: on the left a
blue block far away is called a ball; in the middle a ball cut off by the picture border is called a pen and a block.*

## Depth detector in the simulator (`detector.json`)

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
- `depth_cluster` gives shapes, `elongated` or `compact`, not classes. `learned` knows only the three classes it was trained
  on, and has seen only simulated pictures.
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

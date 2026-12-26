# The whole job: tidying a room

The robot gets a room with a tray and five small objects (blocks, pens, balls) at random places. It is told neither
where they are nor how many there are. It builds the map, searches, picks up what it finds and drops it in the tray.
The simulator's true poses decide what counts. **Simulation only; nothing here has been tried on the real robot yet.**

| scene | in the tray | time | driven | failed picks |
|---|---|---|---|---|
| `seed1.json` | 5 of 5 | 11 min | 42 m | 0 |
| `seed2.json` | 5 of 5 | 12 min | 56 m | 0 |
| `seed3.json` | **4 of 5** | 14 min | 51 m | 5, all on the same ball |
| *fixes 1, 3 and 4 below* | | | | |
| `seed4.json` | 5 of 5 | 13 min | 47 m | 0 |
| `seed5.json` | **3 of 5** | 10 min | 38 m | 1, two pens left behind |
| `seed6.json` | 5 of 5 | 13 min | 59 m | 0 |
| *fixes 5 and 6 below* | | | | |
| new scenes | still to be run | | | |

Time is simulated time. Each scene was run once, on seeds that were not used during development. Nobody helped, and every
run ended by itself.

Together 27 of 30 objects, but the code changed in between. After the fixes, scenes 3 and 5 gave 5 of 5 when repeated. The
fixes were found with those scenes, so this proves little.

[Video of the repeated scene 5](tidy_sim.mp4) (simulation, 3x and 20x speed; `seed5_filmed_after_fix.json`).

## What went wrong in scene 3

1. **The robot knocked the ball away.** It turned next to the ball and its side touched it. Both scans look over small
   objects: the camera scan starts at 3 cm height, the lidar beam is higher still. The robot had an object
   memory, but Nav2 did not know about it. Now a costmap layer
   ([`jgb_rover_costmap`](../../ros2_ws/src/jgb_rover_costmap/src/objects_layer.cpp)) marks every remembered object as an
   obstacle. In the repeated run no object moved before the gripper touched it.
2. **The ball never stopped rolling.** The simulated ball has no rolling resistance and kept its 6 cm/s, so the gripper closed
   on nothing four times.
3. **The fifth try probably had the ball, and let it go.** The camera had seen only a part of it, see
   [picking](../pick/README.md).
4. In scenes 2 and 3 the first search point was skipped, because Nav2 was still starting and refused the goal. The
   behaviour tree now asks again.

## What went wrong in scene 5

5. **A pen blocked its own pickup.** This came from the first fix: the costmap layer marks a pen as a circle, rounded up to whole
   cells, up to 8 cm from its middle. The check for a free place to stand ignored only 7 cm around the target. In a
   test with 100 positions 25 were refused. The ignored circle now follows the size of the object.
6. **No grasp for a pen at 68°.** Between two arm postures there is a gap of 2-3° without a free way to the object. The planner
   now also tries to turn the gripper by 6° to either side.

## Limits

- The 16 search points are a fixed list for this apartment. They see 93 % of its open floor.
- Objects lie at least 30 cm from furniture and walls.
- An object that the robot has not seen yet can still be run over, and one that rolls is not followed.

## Reproduce

```bash
ros2 launch jgb_rover_bringup bringup_sim.launch.py headless:=true headless_rendering:=true rviz:=false camera_pitch:=0.436
ros2 run jgb_rover_tasks tidy_test --objects 5 --seed 1 --out results/tidy/seed1.json     # wait for "ready"
ros2 launch jgb_rover_tidy tidy.launch.py camera_pitch:=0.436
```

Start the simulation anew for every run.

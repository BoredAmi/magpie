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
| `seed7.json` | 5 of 5 | 13 min | 59 m | 0 |
| `seed8.json` | 5 of 5 | 12 min | 48 m | 0 |
| `seed9.json` | 5 of 5 | 12 min | 50 m | 0 |

Time is simulated time. Each scene was run once, on seeds that were not used during development. Nobody helped, and every
run ended by itself.

**With the final code: 15 of 15 objects in three new scenes (7 to 9).** That is a small sample: a true success rate of
about 80 % per object could still give this result by luck. Over all nine scenes it is 42 of 45, but the code changed twice
in between. After the fixes, scenes 3 and 5 gave 5 of 5 when repeated. The fixes were found with those scenes, so this
proves little.

Two things went wrong in scenes 7 to 9, and the robot recovered from both by itself. In scene 7 Nav2 gave up on one search
point because it kept seeing an obstacle ahead. In scene 8 the tray marker was not in view at the first drop, and driving up
again solved it. In all three scenes no object moved before the robot had stopped to pick it up.

[Video of the repeated scene 5](tidy_sim.mp4) (simulation, 3x and 20x speed; `seed5_filmed_after_fix.json`).

## With the learned detector

One run of scene 7 with [the learned detector](../objects/README.md#which-one-is-better) (`segmenter:=learned`,
`learned_seed7.json`): 5 of 5 in the tray, 12 min, 58 m, no failed pick and no failed drive. One run shows that it works in the
loop, not how often. The depth detector stays the default.

- **A first try got stuck** and was stopped. The robot had stopped 9 cm beside a pen. The costmap layer ignores objects that
  touch the robot's outline, but it did not allow for rounding to whole cells, so the pen's cells still touched the outline
  and Nav2 refused every movement. The margin is now one cell diagonal (4 cm).
- **The price:** in the run that counted, the robot was again beside this pen, could leave, and brushed it with its side.
  The pen moved 1.4 cm and was picked up later.
- That pen was named a block when it was picked up, with a measured size of 2 x 2 cm instead of 11 x 2 cm. The grip held.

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
ros2 launch jgb_rover_tidy tidy.launch.py camera_pitch:=0.436                              # segmenter:=learned
```

Start the simulation anew for every run.

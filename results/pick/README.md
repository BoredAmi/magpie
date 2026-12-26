# Picking objects up from the floor

**30 of 30 picks succeeded in simulation** (10 toy blocks, 10 marker pens, 10 balls; 95 % confidence interval of
the success rate: 89-100 %). **Nothing here has been tried on the real arm yet.**

Each trial (`pick_seed2.json`, seed not used during development): the object lies at a random place 0.45-0.80 m away,
up to 26° to the side, turned at random. The robot finds it with the depth camera, drives up, picks it up and raises it
to the carrying pose. The simulator's true pose decides whether the object is really between the fingers.

| | |
|---|---|
| error of the believed object position when the robot has stopped | median 1.1 mm, max 4.6 mm |
| smallest planned clearance between arm and rover | 5.6 mm (5 mm is the limit in the planner) |
| the robot's own verdict (from the gripper opening) | right in 30 of 30, but there was no failure to notice in this run |

An earlier run with a much stronger simulated gripper also gave 30 of 30 (`pick_seed1_strong_grip.json`). That grip was
unrealistic, see below.

## How it works

1. **Look.** Follow one object over several pictures, in the odometry frame.
2. **Drive up** until it is 19 cm in front of the axle ([why there](../reachability/README.md)). The camera loses
   it at about 30 cm, the last 11 cm are driven on odometry.
3. **Plan.** Closed-form IK for several gripper tilts, upright preferred, with collision checks of the whole way:
   arm against rover, floor, itself and the object.
4. **Grasp.** Down in a straight line, close slowly, lift.
5. **Check** the gripper opening after closing, lifting and raising the arm.

## What went wrong on the way

- **The simulator nearly stopped when the gripper closed.** The finger meshes have 28 000 triangles each. In the simulator they
  are now boxes with the measured size (`urdf/so101_simple_gripper.xacro`).
- **The pen was squeezed out of the gripper when the arm folded.** The stowed pose has no room for an object.
  New pose `carry` in `robot_spec.yaml`.
- **Every ball was lost.** Two wrong guesses first (tilted fingers, closing too fast), then a recording of the ball's position step by
  step: it was already rolling before the gripper came down. The arm went through the pose `front_pick`,
  where the fingertips are 1 cm above the floor, just where the object lies. Blocks and pens were touched too, but
  they do not roll. The arm now stays at least 2 cm away from the object, and the planner checks it.

- **With an object in the gripper the robot could not drive: the wheels spun.** The simulated gripper squeezed with
  10 N·m, and the contact solver then got the wheels wrong. With 1.0 N·m the objects are still held and the measured
  motion matches the wheels again.
- **A ball was held and thrown away** (found in the [full loop](../tidy/README.md)). It lay at a wall, half of it
  unseen, so the robot believed that it was 21 mm wide. The fingers stopped at 39 mm, which the robot took for "did not close".
  The check now compares with the opening before closing, not with the believed width.

## Limits

- Grip in the simulator is friction 1.0 and rigid objects. Real fingers slip and bend.
- No sag of the arm and no servo error. The fingertips pass 3 mm above the floor, which is less than the sag expected from
  the real arm: this has to be measured first.
- The object stands alone, at least 12 cm from furniture. The last 60 cm are driven without looking at the scans;
  `jgb_rover_tidy` checks on the map that the way is free before it starts.

## Reproduce

```bash
ros2 launch jgb_rover_bringup bringup_sim.launch.py headless:=true headless_rendering:=true rviz:=false \
    camera_pitch:=0.436 slam:=false
ros2 launch jgb_rover_objects objects.launch.py memory:=false
ros2 run jgb_rover_tasks pick_test --trials 30 --seed 2 --out results/pick/pick_seed2.json
```

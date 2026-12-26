# Navigation (Nav2), simulation

Apartment world, camera 25° down, map built from scratch while driving. Judged with the simulator's true pose.

| check | result |
|---|---|
| 20 random goals (seeds 1 and 2), two rooms | **20/20 reached without contact** |
| true position error at the goal | 4.5 cm mean, 9.8 cm worst (includes the map's own error) |
| smallest gap to a wall or furniture leg | 20 cm |
| 8 cm high box across the path, below the lidar beam | driven around, 22 cm gap |
| goal sent with the arm at `front_pick` | robot does not move; drives again once the arm is stowed |

- The goals were chosen at least 30 cm from obstacles, so tight parking is not tested.
- Three goals needed recoveries (1, 2 and 6). They were each among the first goals of a run, while the map did not
  reach them yet.
- Objects lower than 3 cm are invisible to both scans. When the object detector runs, `jgb_rover_costmap` marks the
  remembered objects as obstacles ([why](../tidy/README.md)). These tests ran without it.
- Not run on the real robot yet. The arm gate only works there with `arm_driver:=read_only` or `on`.

Reproduce: `nav_goals_test --goals 10 --seed 1` (and 2), `nav_safety_test`.

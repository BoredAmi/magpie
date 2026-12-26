"""Put small objects on the floor of the running simulation (or remove them).

  ros2 run jgb_rover_objects spawn_objects --count 8 --seed 3
  ros2 run jgb_rover_objects spawn_objects --at marker_pen blue 0.8 0.1 0.5 --at ball red 1.0 -0.2 0
  ros2 run jgb_rover_objects spawn_objects --clear
Random positions keep clear of furniture, of each other and of the robot. The same seed gives the same scene.
"""
import argparse

import numpy as np

from jgb_rover_objects.objects_core import CLASSES, COLOURS
from jgb_rover_objects.placement_core import FreeSpace, sample_objects
from jgb_rover_objects.sim_tools import ROBOT, Gazebo, world_file


def random_items(space, rng, n, clearance=0.12, keep_clear=((0.0, 0.0, 0.35),)):
    """n objects, classes in turn so that every class appears equally often, colours at random."""
    names, colours = list(CLASSES), list(COLOURS)
    return [(names[i % len(names)], colours[rng.integers(len(colours))], *pose)
            for i, pose in enumerate(sample_objects(space, rng, n, clearance, keep_clear=keep_clear))]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', default='apartment')
    ap.add_argument('--count', type=int, default=0, help='number of random objects')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--clearance', type=float, default=0.12, help='m to furniture and walls')
    ap.add_argument('--at', nargs=5, action='append', default=[], metavar=('CLASS', 'COLOUR', 'X', 'Y', 'YAW'),
                    help=f'classes: {", ".join(CLASSES)}; colours: {", ".join(COLOURS)}')
    ap.add_argument('--clear', action='store_true', help='first remove all objects spawned before')
    args = ap.parse_args()
    sim = Gazebo(args.world)
    if args.clear:
        print(f'removed {sim.clear()} objects')
    items = [(c, col, float(x), float(y), float(yaw)) for c, col, x, y, yaw in args.at]
    for c, col, *_ in items:
        if c not in CLASSES or col not in COLOURS:
            ap.error(f'unknown class or colour: {c} {col}')
    if args.count:
        poses = sim.poses()
        keep = [(*poses[ROBOT][1][:2], 0.35)] if ROBOT in poses else []
        keep += [(*o.position[:2], 0.25) for o in sim.objects()] + [(x, y, 0.25) for _, _, x, y, _ in items]
        items += random_items(FreeSpace(world_file(args.world)), np.random.default_rng(args.seed), args.count,
                              args.clearance, keep)
    if items:
        for name, (_, _, x, y, yaw) in zip(sim.spawn(items), items):
            print(f'{name}: x {x:.3f}  y {y:.3f}  yaw {yaw:.3f}')


if __name__ == '__main__':
    main()

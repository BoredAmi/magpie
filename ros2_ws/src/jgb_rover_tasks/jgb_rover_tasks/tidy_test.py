"""Simulation test of the whole job: a tray and random objects in the apartment, the robot tidies up by itself.

  ros2 launch jgb_rover_bringup bringup_sim.launch.py headless:=true headless_rendering:=true rviz:=false \
      camera_pitch:=0.436
  ros2 run jgb_rover_tasks tidy_test --objects 5 --seed 1 --out results/tidy/seed1.json      # first this
  ros2 launch jgb_rover_tidy tidy.launch.py camera_pitch:=0.436                              # then this

The robot is told neither where the tray is nor where or how many objects there are. At the end the simulator's
true poses decide: an object counts if it lies inside the tray. Start the simulation anew for every run.
"""
import argparse
import json
import os
import time

import numpy as np
import rclpy
from jgb_rover_bringup.drive_tools import DriveHarness
from jgb_rover_objects.objects_core import CLASSES, COLOURS
from jgb_rover_objects.placement_core import FreeSpace, sample_objects
from jgb_rover_objects.sim_tools import Gazebo, world_file
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from jgb_rover_tasks.tray_core import HEIGHT, inside


def spawn_tray(sim, x, y, yaw):
    sim.call('create', 'EntityFactory',
             f'sdf_filename: "model://tray/model.sdf" name: "tray" pose {{ position {{ x: {x} y: {y} }} '
             f'orientation {{ z: {np.sin(yaw / 2)} w: {np.cos(yaw / 2)} }} }}')


def place_objects(rng, n, tray, room, clearance):
    """n objects in the room, away from the walls, the robot, the tray and the space in front of the tray."""
    space = FreeSpace(world_file('apartment'))
    front = [tray[0] - 0.4 * np.cos(tray[2]), tray[1] - 0.4 * np.sin(tray[2])]
    keep = [(0.0, 0.0, 0.35), (tray[0], tray[1], 0.45), (*front, 0.45)]
    poses = [p for p in sample_objects(space, rng, 4 * n, clearance, 0.35, keep)
             if room[0] < p[0] < room[1] and room[2] < p[1] < room[3]][:n]
    if len(poses) < n:
        raise SystemExit('no room for the objects')
    names, colours = list(CLASSES), list(COLOURS)
    return [(names[i % len(names)], colours[rng.integers(len(colours))], *p) for i, p in enumerate(poses)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--objects', type=int, default=5)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--tray', type=float, nargs=3, default=[2.55, -0.9, 0.0], metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--room', type=float, nargs=4, default=[-3.0, 3.0, -2.5, 2.5], metavar=('X0', 'X1', 'Y0', 'Y1'))
    ap.add_argument('--clearance', type=float, default=0.30, help='m from the objects to furniture and walls')
    ap.add_argument('--timeout', type=float, default=1500.0, help='s of simulation time')
    ap.add_argument('--out', default='tidy.json')
    args = ap.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node, sim, rng = DriveHarness({'gt': '/ground_truth/odom'}, name='tidy_test'), Gazebo(), np.random.default_rng(args.seed)
    node.wait_ready()
    spawn_tray(sim, *args.tray)
    items = place_objects(rng, args.objects, args.tray, args.room, args.clearance)
    names = sim.spawn(items)
    events = []

    def on_event(msg):
        stamp, _, rest = msg.data.partition(' ')
        what, _, details = rest.partition(' ')
        events.append({'t': float(stamp), 'event': what, 'details': details})
        print(msg.data[:200], flush=True)
    node.create_subscription(String, '/tidy/events', on_event,
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    print('ready: start tidy.launch.py now', flush=True)
    began, wall = node.now_s(), time.monotonic()
    while rclpy.ok() and not any(e['event'] == 'end' for e in events):
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.now_s() - began > args.timeout or time.monotonic() - wall > 6 * args.timeout:
            break
    ended = any(e['event'] == 'end' for e in events)
    start = next((e['t'] for e in events if e['event'] == 'start'), began)
    seconds = (events[-1]['t'] if ended else node.now_s()) - start
    poses, objects = sim.poses(), []
    for name, item in zip(names, items):
        p = poses[name][1] if name in poses else np.full(3, np.nan)
        objects.append({'name': name, 'start': [round(v, 3) for v in item[2:]], 'end': [round(float(v), 3) for v in p],
                        'in_tray': bool(inside(p, *args.tray) and p[2] < HEIGHT)})
    _, x, y, _ = node.tracks['gt'].arrays()
    count = lambda what: sum(e['event'] == what for e in events)      # noqa: E731
    out = {'settings': vars(args), 'objects': len(objects), 'in_tray': sum(o['in_tray'] for o in objects),
           'finished_by_itself': ended, 'seconds': round(seconds, 1),
           'driven_m': round(float(np.hypot(np.diff(x[::10]), np.diff(y[::10])).sum()), 1),
           'picks': {'tried': count('chosen'), 'ok': count('picked'), 'failed': count('pick_failed')},
           'drops': {'ok': count('delivered'), 'failed': count('place_failed')},
           'navigation_failed': count('navigation_failed'), 'details': objects, 'events': events}
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        json.dump(out, f, indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != 'events'}, indent=1))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

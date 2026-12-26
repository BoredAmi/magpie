"""Object memory against the true object poses, while the robot drives with SLAM.

Start the simulation with SLAM and `objects.launch.py`, the robot standing at its start pose. The script places
objects away from the route, lets waypoint_tour.py (jgb_rover_bringup) drive through both rooms, and compares
/objects/map with the truth. Then it takes away remembered objects near the robot, turns the robot once and
checks that they, and only they, are forgotten.

  ros2 run jgb_rover_objects eval_memory --seed 200 --out results/objects/memory.json

The map starts where the robot starts, so map and world coordinates agree if the robot was spawned at the
origin; the position error therefore contains the SLAM error.
"""
import argparse
import importlib.util
import json
import os
import signal
import subprocess
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TwistStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from vision_msgs.msg import Detection3DArray

from jgb_rover_objects.camera_core import depth_to_metres
from jgb_rover_objects.eval_core import match, yaw_error
from jgb_rover_objects.objects_core import CLASSES, COLOURS
from jgb_rover_objects.placement_core import FreeSpace, sample_objects
from jgb_rover_objects.render_core import visible_masks
from jgb_rover_objects.ros_tools import from_msg, stamp_s
from jgb_rover_objects.sim_tools import Gazebo, SimCamera, world_file
from jgb_rover_objects.spawn_objects import random_items


def tour_script() -> str:
    return os.path.join(get_package_prefix('jgb_rover_bringup'), 'lib', 'jgb_rover_bringup', 'waypoint_tour.py')


def route_circles(radius=0.33, step=0.1) -> list:
    """Circles (x, y, r) along the route of the tour, where no object may lie."""
    spec = importlib.util.spec_from_file_location('waypoint_tour', tour_script())
    tour = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tour)
    pts = np.array([p[:2] for p in tour.TOUR])
    out = []
    for a, b in zip(pts, pts[1:]):
        n = max(1, int(np.ceil(np.hypot(*(b - a)) / step)))
        out += [(*(a + (b - a) * k / n), radius) for k in range(n + 1)]
    return out


def scene(space, rng, n, n_near) -> list:
    """Random objects, n_near of them 0.6 to 1.2 m from the end of the route, where the removal is tested."""
    route = route_circles()
    end = np.array(route[-1][:2])
    items = random_items(space, rng, n, keep_clear=route)
    names, colours = list(CLASSES), list(COLOURS)
    while len(items) < n + n_near:
        (x, y, yaw), = sample_objects(space, rng, 1, keep_clear=route + [(i[2], i[3], 0.25) for i in items])
        if 0.6 < np.hypot(x - end[0], y - end[1]) < 1.2:
            items.append((names[len(items) % len(names)], colours[rng.integers(len(colours))], x, y, yaw))
    return items


class Watcher(SimCamera):
    """Collects /objects/map and counts how often each object could be seen well."""

    def __init__(self, reach):
        super().__init__('eval_memory')
        self.reach, self.objects, self.views, self.last_look = reach, [], {}, 0.0
        self.memory = None
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Detection3DArray, '/objects/map', lambda m: setattr(self, 'memory', m), latched)

    def look(self, base_camera, every=0.5):
        image = self.latest.get('depth')
        if image is None or not self.odom or stamp_s(image.header.stamp) < self.last_look + every:
            return
        self.last_look = stamp_s(image.header.stamp)
        cam = base_camera.moved(*self.robot_pose(self.last_look))
        depth = depth_to_metres(self.bridge.imgmsg_to_cv2(image, 'passthrough'))
        for o, (seen, full) in zip(self.objects, visible_masks(cam, self.objects, depth)):
            if full.any() and seen.sum() >= 0.7 * full.sum() \
                    and np.hypot(*(o.position - cam.t)[:2]) < self.reach:
                self.views[o.name] = self.views.get(o.name, 0) + 1

    def remembered(self) -> dict:
        return {} if self.memory is None else {d.id: from_msg(d) for d in self.memory.detections}

    def turn_once(self, base_camera, rate=0.4):
        """A little more than one full turn on the spot, measured by the true pose."""
        turned, last = 0.0, None
        while turned < 2 * np.pi + 0.3:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_footprint'
            msg.twist.angular.z = rate
            self.cmd.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            q = self.odom[-1].pose.pose.orientation
            yaw = 2 * np.arctan2(q.z, q.w)
            turned += 0.0 if last is None else abs(np.arctan2(np.sin(yaw - last), np.cos(yaw - last)))
            last = yaw
            self.look(base_camera)
        self.cmd.publish(TwistStamped(header=msg.header))
        self.wait(2.0)


def compare(remembered: dict, objects, views, gate) -> dict:
    """Pairs of remembered and true objects, and what is left over on both sides."""
    ids = list(remembered)
    pairs = match([remembered[i].position for i in ids], [o.position for o in objects], gate)
    rows = []
    for i, j in pairs:
        d, o = remembered[ids[i]], objects[j]
        e = d.position - o.position
        rows.append({'id': ids[i], 'object': o.name, 'views': views.get(o.name, 0), 'label': d.label,
                     'error_m': round(float(np.hypot(*e[:2])), 4), 'offset_m': e[:2].round(4).tolist(),
                     'yaw_error_deg': None if o.cls.yaw_period == 0 else round(float(np.degrees(
                         yaw_error(d.yaw, o.yaw, o.cls.yaw_period))), 1)})
    found = {r['object'] for r in rows}
    hit = {i for i, _ in pairs}
    return {'matched': rows,
            'not_remembered': [{'object': o.name, 'views': views.get(o.name, 0)}
                               for o in objects if o.name not in found],
            'false': [remembered[k].position.round(3).tolist() for n, k in enumerate(ids) if n not in hit]}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', default='apartment')
    ap.add_argument('--seed', type=int, default=200)
    ap.add_argument('--objects', type=int, default=9)
    ap.add_argument('--near', type=int, default=3, help='further objects close to the end of the route')
    ap.add_argument('--reach', type=float, default=1.5, help='m, views from further away do not count')
    ap.add_argument('--min-views', type=int, default=4, help='half-second looks that make an object findable')
    ap.add_argument('--gate', type=float, default=0.10)
    ap.add_argument('--out', default=None)
    args = ap.parse_args()

    space, sim = FreeSpace(world_file(args.world)), Gazebo(args.world)
    rclpy.init()
    node = Watcher(args.reach)
    tour = None
    try:
        sim.clear()
        items = scene(space, np.random.default_rng(args.seed), args.objects, args.near)
        sim.spawn(items)
        camera = node.base_camera()
        node.objects = sim.objects()
        tour = subprocess.Popen(['python3', tour_script()], start_new_session=True)
        while tour.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.look(camera)
        node.wait(1.0)
        after_tour = compare(node.remembered(), node.objects, node.views, args.gate)

        robot = node.robot_pose(stamp_s(node.odom[-1].header.stamp))[1]
        near = [r['object'] for r in after_tour['matched'] for o in node.objects if o.name == r['object']
                and 0.5 < np.hypot(*(o.position - robot)[:2]) < 1.3 and space.line_of_sight(robot[:2], o.position[:2])]
        taken = near[:max(1, len(near) // 2)]
        for name in taken:
            sim.remove(name)
        gone = [o.position for o in node.objects if o.name in taken]
        left = [o for o in node.objects if o.name not in taken]
        before = node.remembered()
        node.objects = left
        node.turn_once(camera)
        after_removal = compare(node.remembered(), left, node.views, args.gate)
        ghosts = match([d.position for d in node.remembered().values()], gone, args.gate)
    finally:
        if tour is not None and tour.poll() is None:
            os.killpg(tour.pid, signal.SIGINT)
        node.destroy_node()
        rclpy.try_shutdown()

    findable = [o for o in after_tour['matched'] + after_tour['not_remembered'] if o['views'] >= args.min_views]
    good = [r for r in after_tour['matched'] if r['views'] >= args.min_views]
    err = np.array([r['error_m'] for r in after_tour['matched']] or [np.nan])
    n, false = len(after_tour['matched']), len(after_tour['false'])
    result = {
        'settings': {k: v for k, v in vars(args).items() if k != 'out'},
        'objects': args.objects + args.near, 'findable': len(findable),
        'recall_findable': round(len(good) / len(findable), 4) if findable else None,
        'precision': round(n / (n + false), 4) if n + false else None,
        'position_error_mm': {'median': round(1e3 * float(np.median(err)), 1),
                              'max': round(1e3 * float(err.max()), 1)},
        'after_tour': after_tour,
        'removal': {'taken_away': taken, 'remembered_before': len(before),
                    'remembered_after': len(after_removal['matched']) + len(after_removal['false']),
                    'still_remembered_although_gone': len(ghosts),
                    'wrongly_forgotten': [o['object'] for o in after_removal['not_remembered']
                                          if o['object'] in {r['object'] for r in after_tour['matched']}]}}
    print(json.dumps(result, indent=1))
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(result, indent=1))


if __name__ == '__main__':
    main()

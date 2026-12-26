"""Detector against the true object poses in the running simulation.

The object_detector node must run; start the simulation with slam:=false, because the robot is put at random
viewpoints. An object counts as seen (and must be detected) if at least --min-visible of its outline was really
visible to the depth camera; how small it is in the picture does not excuse a miss.

  ros2 run jgb_rover_objects eval_detector --seed 100 --scenes 5 --views 10 --out results/objects/detector.json
"""
import argparse
import json
from pathlib import Path

import numpy as np
import rclpy
from vision_msgs.msg import Detection3DArray

from jgb_rover_objects.camera_core import depth_to_metres
from jgb_rover_objects.eval_core import match, summarise, yaw_error
from jgb_rover_objects.objects_core import CLASSES
from jgb_rover_objects.placement_core import FreeSpace, sample_viewpoint
from jgb_rover_objects.render_core import visible_masks
from jgb_rover_objects.ros_tools import from_msg, stamp_s
from jgb_rover_objects.sim_tools import ROBOT, Gazebo, SimCamera, world_file
from jgb_rover_objects.spawn_objects import random_items

MAX_DISTANCE = 2.0         # m, the detector does not look further (depth_cluster.max_range)


class Recorder(SimCamera):
    def __init__(self):
        super().__init__('eval_detector')
        self.found, self.depths = {}, {}
        self.create_subscription(Detection3DArray, '/objects/detections',
                                 lambda m: self.found.__setitem__(stamp_s(m.header.stamp), m), 10)

    def detections(self, after):
        """First detector output for a picture taken after the given time, with that depth picture."""
        self.found.clear()
        self.depths.clear()

        def ready():
            d = self.latest.get('depth')
            if d is not None:
                self.depths[stamp_s(d.header.stamp)] = d
            return any(s > after and s in self.depths for s in self.found)
        self.spin_until(ready)
        stamp = min(s for s in self.found if s > after and s in self.depths)
        return stamp, self.found[stamp], self.depths[stamp]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', default='apartment')
    ap.add_argument('--seed', type=int, default=100)
    ap.add_argument('--scenes', type=int, default=5)
    ap.add_argument('--objects', type=int, default=9)
    ap.add_argument('--views', type=int, default=10, help='viewpoints per scene')
    ap.add_argument('--clearance', type=float, default=0.12, help='m between objects and furniture')
    ap.add_argument('--min-visible', type=float, default=0.7)
    ap.add_argument('--gate', type=float, default=0.05, help='m, a detection further off is wrong')
    ap.add_argument('--out', default=None)
    ap.add_argument('--save-frames', default=None, help='folder for the depth pictures (npz), to replay offline')
    args = ap.parse_args()

    rng = np.random.default_rng(args.seed)
    space, sim = FreeSpace(world_file(args.world)), Gazebo(args.world)
    rclpy.init()
    node = Recorder()
    truths, false_pos, placements, frames = [], [], 0, 0
    try:
        camera = node.base_camera()
        for scene in range(args.scenes):
            sim.clear()
            sim.spawn(random_items(space, rng, args.objects, args.clearance, keep_clear=()))
            node.wait(1.0)
            objects = sim.objects()
            placements += len(objects)
            for view in range(args.views):
                target = objects[view % len(objects)].position
                pose = sample_viewpoint(space, rng, target, [o.position for o in objects], distance=(0.45, 2.0))
                if pose is None:
                    print(f'scene {scene} view {view}: no free viewpoint, skipped')
                    continue
                sim.move(ROBOT, *pose)
                node.wait(0.8)
                stamp, msg, image = node.detections(node.now_s())
                depth = depth_to_metres(node.bridge.imgmsg_to_cv2(image, 'passthrough'))
                R, t = node.robot_pose(stamp)
                cam = camera.moved(R, t)
                frames += 1
                found = [from_msg(d) for d in msg.detections]
                xy = [(R @ d.position + t) for d in found]
                pairs = {j: i for i, j in match(xy, [o.position for o in objects], args.gate)}
                robot_yaw = np.arctan2(R[1, 0], R[0, 0])
                hidden = []
                for j, (o, (seen, full)) in enumerate(zip(objects, visible_masks(cam, objects, depth))):
                    distance = float(np.hypot(*(o.position - cam.t)[:2]))
                    share = seen.sum() / full.sum() if full.any() else 0.0
                    r, c = np.nonzero(full)
                    cut = full.any() and (r.min() == 0 or c.min() == 0 or r.max() == cam.height - 1
                                          or c.max() == cam.width - 1)
                    if share < args.min_visible or cut or distance > MAX_DISTANCE:
                        hidden.append(j)                           # neither a miss nor a success
                        continue
                    d = found[pairs[j]] if j in pairs else None
                    rec = {'scene': scene, 'view': view, 'object': o.name, 'class': o.cls.name, 'colour': o.colour,
                           'distance': distance, 'pixels': int(seen.sum()),
                           'detected': d is not None}
                    if d is not None:
                        rec.update(error_m=float(np.hypot(*(xy[pairs[j]] - o.position)[:2])), label=d.label,
                                   height_error_m=float(d.size[2] - o.cls.size[2]), score=round(d.score, 3),
                                   yaw_error_rad=yaw_error(d.yaw + robot_yaw, o.yaw, o.cls.yaw_period))
                    truths.append(rec)
                near_hidden = [objects[j].position for j in hidden]
                for i, p in enumerate(xy):
                    if i in pairs.values() or any(np.hypot(*(p - q)[:2]) < 0.10 for q in near_hidden):
                        continue
                    false_pos.append({'scene': scene, 'view': view, 'xy_world': p[:2].round(3).tolist(),
                                      'distance': float(np.hypot(*(p - cam.t)[:2])), 'score': found[i].score})
                if args.save_frames:
                    Path(args.save_frames).mkdir(parents=True, exist_ok=True)
                    np.savez_compressed(Path(args.save_frames) / f'{args.seed}_{scene}_{view}.npz', depth=depth,
                                        R=R, t=t, names=[o.name for o in objects],
                                        positions=[o.position for o in objects], rotations=[o.R for o in objects])
            print(f'scene {scene}: {placements} placements, {len(truths)} sightings, {len(false_pos)} false')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    fp = [f['distance'] for f in false_pos]
    pens = [r for r in truths if r['class'] == 'marker_pen']
    sighted = {(r['scene'], r['object']) for r in truths if r['distance'] < 1.5}
    result = {
        'settings': {k: v for k, v in vars(args).items() if k not in ('out', 'save_frames')},
        'placements': placements, 'pictures': frames,
        'placements_seen_within_1.5m': len(sighted),
        'within_1.5m': summarise(truths, fp, 0.0, 1.5),
        'by_distance': {f'{lo:.1f}-{hi:.1f} m': summarise(truths, fp, lo, hi)
                        for lo, hi in ((0.3, 0.6), (0.6, 0.9), (0.9, 1.2), (1.2, 1.5), (1.5, 1.8), (1.8, 2.0))},
        'by_class_within_1.5m': {c: summarise([r for r in truths if r['class'] == c], [], 0.0, 1.5)
                                 for c in CLASSES},
        'marker_pen_yaw_within_1.5m': summarise(pens, [], 0.0, 1.5)['yaw_error_deg'],
        'share_with_position_error_below_15mm_within_1.5m': round(float(np.mean(
            [r['error_m'] <= 0.015 for r in truths if r['detected'] and r['distance'] < 1.5] or [0])), 4),
        'missed': [r for r in truths if not r['detected']], 'false_positives': false_pos, 'sightings': truths}
    for c in result['by_class_within_1.5m'].values():
        c.pop('precision'), c.pop('false_positives')               # a false detection has no true class
    print(json.dumps({k: result[k] for k in ('placements', 'pictures', 'placements_seen_within_1.5m',
                                             'within_1.5m', 'by_distance', 'by_class_within_1.5m')}, indent=1))
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(result, indent=1))


if __name__ == '__main__':
    main()

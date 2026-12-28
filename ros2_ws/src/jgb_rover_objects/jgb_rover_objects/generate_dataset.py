"""Labelled pictures from the running simulation, in COCO format.

Every scene has new random objects; the robot is moved to random viewpoints and takes one colour picture at
each. Masks come from ray casting the true object shapes at their true poses, minus the pixels where the depth
camera saw something nearer. Start the simulation with slam:=false, because the robot jumps around.

  ros2 run jgb_rover_objects generate_dataset --out /tmp/objects_dataset --images 50 --seed 1
Writes images/*.png, depth/*.png (16 bit, mm, like the RealSense), annotations.json and overlays/*.jpg to check.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import rclpy

from jgb_rover_objects.coco_core import CocoWriter
from jgb_rover_objects.objects_core import CLASSES
from jgb_rover_objects.placement_core import FreeSpace, sample_viewpoint
from jgb_rover_objects.render_core import visible_masks
from jgb_rover_objects.sim_tools import ROBOT, Gazebo, SimCamera, world_file
from jgb_rover_objects.spawn_objects import random_items


def overlay(colour, labelled):
    img = colour.copy()
    for obj, mask in labelled:
        contours = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
        cv2.drawContours(img, contours, -1, (255, 0, 255), 1)
        r, c = np.nonzero(mask)
        cv2.putText(img, obj.cls.name, (int(c.min()), int(r.min()) - 4), cv2.FONT_HERSHEY_PLAIN, 0.8, (255, 0, 255))
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--world', default='apartment')
    ap.add_argument('--images', type=int, default=50)
    ap.add_argument('--per-scene', type=int, default=10, help='pictures before the objects are replaced')
    ap.add_argument('--objects', type=int, default=9, help='objects per scene')
    ap.add_argument('--max-distance', type=float, default=1.6, help='m, robot to the object it looks at')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--min-pixels', type=int, default=20, help='smaller visible parts are not labelled')
    args = ap.parse_args()
    out = Path(args.out)
    for d in ('images', 'depth', 'overlays'):
        (out / d).mkdir(parents=True, exist_ok=True)

    rng = np.random.default_rng(args.seed)
    space, sim = FreeSpace(world_file(args.world)), Gazebo(args.world)
    rclpy.init()
    node = SimCamera('generate_dataset')
    coco = CocoWriter(f'jgb_rover small objects, Gazebo {args.world}, seed {args.seed}')
    camera, objects, n = node.base_camera(), [], 0
    try:
        while n < args.images:
            if n % args.per_scene == 0:
                sim.clear()
                sim.spawn(random_items(space, rng, args.objects, keep_clear=()))
                node.wait(1.0)
                objects = sim.objects()
            target = objects[rng.integers(len(objects))].position
            view = sample_viewpoint(space, rng, target, [o.position for o in objects],
                                    distance=(0.45, args.max_distance))
            if view is None:
                continue
            sim.move(ROBOT, *view)
            node.wait(0.8)
            stamp, depth, colour = node.picture(node.now_s())
            cam = camera.moved(*node.robot_pose(stamp))
            name = f'{n:05d}.png'
            image_id = coco.add_image(name, cam.width, cam.height, camera_position=cam.t.round(4).tolist(),
                                      camera_rotation=cam.R.round(5).tolist(), K=cam.K.tolist(),
                                      robot_position=(p := node.robot_pose(stamp))[1].round(4).tolist(),
                                      robot_rotation=p[0].round(5).tolist(),
                                      objects=[{'name': o.name, 'position': o.position.round(4).tolist(),
                                                'rotation': o.R.round(5).tolist()} for o in objects])
            labelled = []
            for obj, (seen, full) in zip(objects, visible_masks(cam, objects, depth)):
                if seen.sum() < args.min_pixels:
                    continue
                coco.add_mask(image_id, obj.cls.category_id, seen, colour=obj.colour,
                              visible_fraction=round(float(seen.sum() / full.sum()), 3),
                              position_world=obj.position.round(4).tolist(), yaw_world=round(obj.yaw, 4))
                labelled.append((obj, seen))
            cv2.imwrite(str(out / 'images' / name), colour)
            cv2.imwrite(str(out / 'depth' / name), np.nan_to_num(depth * 1000).clip(0, 65535).astype(np.uint16))
            cv2.imwrite(str(out / 'overlays' / name.replace('png', 'jpg')), overlay(colour, labelled))
            n += 1
        (out / 'annotations.json').write_text(json.dumps(coco.data))
        names = [a['category_id'] for a in coco.data['annotations']]
        print(f'{n} pictures, {len(names)} labels: '
              + ', '.join(f'{c.name} {names.count(c.category_id)}' for c in CLASSES.values()) + f' -> {out}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

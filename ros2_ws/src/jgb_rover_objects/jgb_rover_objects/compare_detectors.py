"""Both detectors on the same stored pictures (generate_dataset), with clean and with stereo-like depth.

Needs neither the simulator nor a running node:
  ros2 run jgb_rover_objects compare_detectors --data ~/magpie_data/test_workshop --out results/objects/x.json
Which objects had to be found is always decided with the clean depth, so all columns count the same objects.
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from jgb_rover_objects.camera_core import Camera, depth_to_metres
from jgb_rover_objects.eval_core import report, score_picture
from jgb_rover_objects.learned_core import LearnedConfig, LearnedSegmenter
from jgb_rover_objects.localise_core import localise
from jgb_rover_objects.objects_core import ObjectPose, parse_name
from jgb_rover_objects.segment_core import DepthClusterConfig, DepthClusterSegmenter, Frame
from jgb_rover_objects.stereo_core import StereoConfig, degrade

# The second one was tuned for the stereo errors on validation pictures of the apartment, so that the comparison is fair.
METHODS = {'depth_cluster': lambda model: DepthClusterSegmenter(),
           'depth_cluster_tuned': lambda model: DepthClusterSegmenter(DepthClusterConfig(min_height=0.016)),
           'learned': lambda model: LearnedSegmenter(LearnedConfig(model))}
DEPTHS = {'clean': 0.0, 'stereo': 1.0, 'stereo x2': 2.0}


def pictures(folder: Path):
    """Yields (record, colour, depth, camera in the world, robot R, t, objects)."""
    for im in json.loads((folder / 'annotations.json').read_text())['images']:
        colour = cv2.imread(str(folder / 'images' / im['file_name']))
        depth = depth_to_metres(cv2.imread(str(folder / 'depth' / im['file_name']), cv2.IMREAD_UNCHANGED))
        cam = Camera(np.array(im['K']), im['width'], im['height'], np.array(im['camera_rotation']),
                     np.array(im['camera_position']))
        objects = [ObjectPose(*parse_name(o['name']), np.array(o['position']), np.array(o['rotation']), o['name'])
                   for o in im['objects']]
        yield im, colour, depth, cam, np.array(im['robot_rotation']), np.array(im['robot_position']), objects


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', required=True)
    ap.add_argument('--model', default='', help='ONNX file, default: the one in the package')
    ap.add_argument('--methods', nargs='+', default=list(METHODS), choices=list(METHODS))
    ap.add_argument('--min-score', type=float, default=0.2)
    ap.add_argument('--limit', type=int, default=None, help='only the first pictures')
    ap.add_argument('--out', default=None)
    args = ap.parse_args()
    segmenters = {m: METHODS[m](args.model) for m in args.methods}
    records = {(m, d): ([], [], []) for m in segmenters for d in DEPTHS}
    for n, (im, colour, clean, cam, R, t, objects) in enumerate(pictures(Path(args.data).expanduser())):
        if args.limit and n >= args.limit:
            break
        on_robot = Camera(cam.K, cam.width, cam.height, R.T @ cam.R, R.T @ (cam.t - t))
        for name, k in DEPTHS.items():
            depth = clean if k == 0 else degrade(clean, cam.K[0, 0], np.random.default_rng(im['id']),
                                                 StereoConfig().scaled(k))
            for method, segmenter in segmenters.items():
                frame = Frame(depth.copy(), on_robot, colour)
                t0 = time.perf_counter()
                found = [localise(frame, i) for i in segmenter.segment(frame) if i.score >= args.min_score]
                truths, wrong, ms = records[method, name]
                ms.append(1e3 * (time.perf_counter() - t0))
                a, b = score_picture([d for d in found if d], objects, cam, clean, R, t)
                # A scene is one set of objects; its first object number is not repeated.
                where = {'scene': im['objects'][0]['name'] + str(im['objects'][0]['position']), 'picture': im['id']}
                truths += [{**where, **r} for r in a]
                wrong += [{**where, **r} for r in b]
    out = {'data': Path(args.data).name, 'min_score': args.min_score, 'results': {}}
    print(f'{"method":20s}{"depth":11s}{"seen":>5s}{"found":>6s}{"recall":>8s}{"false":>6s}{"precis.":>8s}'
          f'{"pos. median/p90/max mm":>25s}{"pen yaw med.":>13s}{"class ok":>9s}{"ms":>5s}')
    for (method, name), (truths, wrong, ms) in records.items():
        r = report(truths, wrong)
        r['ms_per_picture'] = round(float(np.median(ms)), 1)
        named = [x for x in truths if x['detected'] and x['distance'] < 1.5 and x['label'] in ('toy_block', 'marker_pen',
                                                                                               'ball')]
        r['class_right_within_1.5m'] = (round(float(np.mean([x['label'] == x['class'] for x in named])), 4)
                                        if named else None)
        out['results'].setdefault(method, {})[name] = r
        s, yaw = r['within_1.5m'], r['marker_pen_yaw_within_1.5m']
        e = s['position_error_mm'] or dict.fromkeys(('median', 'p90', 'max'), float('nan'))
        print(f'{method:20s}{name:11s}{s["objects_seen"]:5d}{s["detected"]:6d}{s["recall"] or 0:8.3f}'
              f'{s["false_positives"]:6d}{s["precision"] or 0:8.3f}'
              f'{e["median"]:11.1f} /{e["p90"]:5.1f} /{e["max"]:5.1f}{yaw["median"] if yaw else float("nan"):13.1f}'
              f'{r["class_right_within_1.5m"] or float("nan"):9.3f}{r["ms_per_picture"]:5.0f}')
    if args.out:
        for by_depth in out['results'].values():
            for r in by_depth.values():
                for single in ('sightings', 'missed', 'false_positives'):          # only the tables, or files get huge
                    r.pop(single)
        Path(args.out).write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()

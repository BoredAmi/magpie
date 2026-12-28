"""Compare detections with true object poses, no ROS imports."""
import numpy as np
from scipy.optimize import linear_sum_assignment

from jgb_rover_objects.objects_core import CLASSES
from jgb_rover_objects.render_core import visible_masks


def yaw_error(measured: float, true: float, period: float) -> float:
    """Smallest angle [rad] between two directions that repeat after `period`; nan if yaw means nothing."""
    return float('nan') if period == 0 else abs((measured - true + period / 2) % period - period / 2)


def match(found, true, gate=0.05) -> list:
    """Best one-to-one pairs (found index, true index) of xy positions closer than the gate."""
    if len(found) == 0 or len(true) == 0:
        return []
    f, t = np.asarray(found, float)[:, None, :2], np.asarray(true, float)[None, :, :2]
    dist = np.hypot(*np.moveaxis(f - t, -1, 0))
    cost = np.where(dist < gate, dist, 1e3)
    return [(int(i), int(j)) for i, j in zip(*linear_sum_assignment(cost)) if cost[i, j] < 1e3]


def _stats(values, scale, digits):
    v = np.asarray([x for x in values if np.isfinite(x)], float) * scale
    if v.size == 0:
        return None
    return {'n': int(v.size), 'mean': round(float(v.mean()), digits), 'median': round(float(np.median(v)), digits),
            'p90': round(float(np.percentile(v, 90)), digits), 'max': round(float(v.max()), digits)}


def summarise(truths, false_positives, lo, hi) -> dict:
    """truths: dicts with distance, detected and, if detected, error_m and yaw_error_rad.
    false_positives: distances of the detections that match nothing. Range lo <= distance < hi."""
    t = [r for r in truths if lo <= r['distance'] < hi]
    fp = sum(lo <= d < hi for d in false_positives)
    hit = [r for r in t if r['detected']]
    return {'objects_seen': len(t), 'detected': len(hit), 'false_positives': int(fp),
            'recall': round(len(hit) / len(t), 4) if t else None,
            'precision': round(len(hit) / (len(hit) + fp), 4) if hit or fp else None,
            'position_error_mm': _stats([r['error_m'] for r in hit], 1e3, 1),
            'yaw_error_deg': _stats([r['yaw_error_rad'] for r in hit], 180 / np.pi, 1)}


def score_picture(found, objects, cam, depth, R, t, min_visible=0.7, gate=0.05, max_distance=2.0):
    """Compare the detections of one picture (in base_footprint) with the true objects (in the world).

    cam: camera in the world, depth: what it really saw, R, t: robot in the world. Returns (one record per object
    that had to be found, one record per false detection). Objects that are mostly hidden, cut off by the picture
    border or further than max_distance count neither as a miss nor as a success.
    """
    xy = [(R @ d.position + t) for d in found]
    pairs = {j: i for i, j in match(xy, [o.position for o in objects], gate)}
    robot_yaw = np.arctan2(R[1, 0], R[0, 0])
    truths, hidden = [], []
    for j, (o, (seen, full)) in enumerate(zip(objects, visible_masks(cam, objects, depth))):
        distance = float(np.hypot(*(o.position - cam.t)[:2]))
        share = seen.sum() / full.sum() if full.any() else 0.0
        r, c = np.nonzero(full)
        cut = full.any() and (r.min() == 0 or c.min() == 0 or r.max() == cam.height - 1 or c.max() == cam.width - 1)
        if share < min_visible or cut or distance > max_distance:
            hidden.append(o.position)
            continue
        d = found[pairs[j]] if j in pairs else None
        rec = {'object': o.name, 'class': o.cls.name, 'colour': o.colour, 'distance': distance,
               'pixels': int(seen.sum()), 'detected': d is not None}
        if d is not None:
            rec.update(error_m=float(np.hypot(*(xy[pairs[j]] - o.position)[:2])), label=d.label,
                       height_error_m=float(d.size[2] - o.cls.size[2]), score=round(d.score, 3),
                       yaw_error_rad=yaw_error(d.yaw + robot_yaw, o.yaw, o.cls.yaw_period))
        truths.append(rec)
    wrong = [{'xy_world': p[:2].round(3).tolist(), 'distance': float(np.hypot(*(p - cam.t)[:2])),
              'score': found[i].score}
             for i, p in enumerate(xy)
             if i not in pairs.values() and not any(np.hypot(*(p - q)[:2]) < 0.10 for q in hidden)]
    return truths, wrong


def report(truths, false_pos) -> dict:
    """Tables over all records of score_picture (which also need 'scene')."""
    fp = [f['distance'] for f in false_pos]
    pens = [r for r in truths if r['class'] == 'marker_pen']
    near = [r for r in truths if r['detected'] and r['distance'] < 1.5]
    result = {
        'placements_seen_within_1.5m': len({(r['scene'], r['object']) for r in truths if r['distance'] < 1.5}),
        'within_1.5m': summarise(truths, fp, 0.0, 1.5),
        'by_distance': {f'{lo:.1f}-{hi:.1f} m': summarise(truths, fp, lo, hi)
                        for lo, hi in ((0.3, 0.6), (0.6, 0.9), (0.9, 1.2), (1.2, 1.5), (1.5, 1.8), (1.8, 2.0))},
        'by_class_within_1.5m': {c: summarise([r for r in truths if r['class'] == c], [], 0.0, 1.5)
                                 for c in CLASSES},
        'marker_pen_yaw_within_1.5m': summarise(pens, [], 0.0, 1.5)['yaw_error_deg'],
        'share_with_position_error_below_15mm_within_1.5m': round(float(np.mean(
            [r['error_m'] <= 0.015 for r in near] or [0])), 4),
        'missed': [r for r in truths if not r['detected']], 'false_positives': false_pos, 'sightings': truths}
    for c in result['by_class_within_1.5m'].values():
        c.pop('precision'), c.pop('false_positives')               # a false detection has no true class
    return result

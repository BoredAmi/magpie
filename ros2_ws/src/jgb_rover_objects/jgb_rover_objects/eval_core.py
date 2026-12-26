"""Compare detections with true object poses, no ROS imports."""
import numpy as np
from scipy.optimize import linear_sum_assignment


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

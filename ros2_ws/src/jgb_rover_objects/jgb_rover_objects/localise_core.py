"""Instance mask + depth -> position, size and long axis on the floor. No ROS imports.

The camera sees only the near and the upper side of an object, so the mean of its points lies in front of the
real centre. The hidden half is estimated with one assumption: the object is about as deep as it is high (or as
wide, if that is less). That holds for blocks, pens and balls; it is wrong for upright bottles or flat cards.
"""
from dataclasses import dataclass, field

import numpy as np

from jgb_rover_objects.objects_core import CLASSES
from jgb_rover_objects.segment_core import Frame, InstanceMask

ELONGATED = 'elongated'
COMPACT = 'compact'


@dataclass
class Detection:
    position: np.ndarray                 # (3,) centre in base_footprint
    size: np.ndarray                     # (3,) long axis, short axis, height
    yaw: float                           # long axis; period pi if elongated, pi / 2 if compact
    label: str                           # class of the segmenter, or elongated | compact
    score: float
    covariance: np.ndarray = field(default_factory=lambda: np.eye(3) * 1e-4)   # of the position
    yaw_std: float = np.pi               # rad
    pixels: int = 0


def position_covariance(direction, distance) -> np.ndarray:
    """Position noise: along the line of sight worse than across, growing with the distance."""
    along, across = 0.005 + 0.004 * distance ** 2, 0.003 + 0.002 * distance
    r = np.array([direction[0], direction[1], 0.0])
    cov = across ** 2 * np.eye(3) + (along ** 2 - across ** 2) * np.outer(r, r)
    cov[2, 2] = 0.004 ** 2
    return cov


def corner_yaw(xy, view, noise) -> float:
    """Yaw in [0, pi/2) of the visible corner of a box: every point must lie on one of the two near sides."""
    angles = np.radians(np.arange(0, 90, 2.5))
    best = (np.inf, 0.0)
    for th in angles:
        a = np.array([np.cos(th), np.sin(th)])
        b = np.array([-a[1], a[0]])
        a, b = (v if v @ view >= 0 else -v for v in (a, b))        # both point away from the camera
        u, v = xy @ a, xy @ b
        su, sv = (np.hypot(noise * abs(w @ view), 0.001) for w in (a, b))
        u0, v0 = np.percentile(u, 15), np.percentile(v, 15)
        for _ in range(4):
            du, dv = (u - u0) / su, (v - v0) / sv
            on_u = np.abs(du) < np.abs(dv)
            u0 = u[on_u].mean() if on_u.any() else u0
            v0 = v[~on_u].mean() if (~on_u).any() else v0
        cost = np.minimum(np.abs((u - u0) / su), np.abs((v - v0) / sv)).clip(max=4).mean()
        best = min(best, (cost, float(th)))
    return best[1]


def localise(frame: Frame, inst: InstanceMask, depth_noise=0.005) -> Detection:
    """None if the mask has too few depth pixels."""
    rows, cols = np.nonzero(inst.mask & np.isfinite(frame.smooth_depth))
    if rows.size < 6:
        return None
    cam = frame.camera
    p = frame.points[rows, cols].astype(np.float64)
    h = frame.heights[rows, cols].astype(np.float64)
    rel = p[:, :2] - cam.t[:2]
    dist = np.hypot(*rel.T)
    keep = np.abs(dist - np.median(dist)) < 0.12                  # pixels of the background at the mask edge
    p, h, rel, dist = p[keep], h[keep], rel[keep], dist[keep]
    if len(p) < 6:
        return None
    xy, distance = p[:, :2], float(np.median(dist))
    view = rel.mean(axis=0)
    view /= np.linalg.norm(view)
    side = np.array([-view[1], view[0]])
    pixel = distance / cam.K[0, 0]
    height = float(np.percentile(h, 97)) + 0.5 * pixel
    elevation = np.arctan2(cam.t[2] - height / 2, distance)
    # Mean distance of the visible surface to the centre, in half depths: 1 for the front of a box, 2/3 for a
    # ball, less when the camera also sees the top.
    offset = 0.85 * np.cos(elevation) / (np.cos(elevation) + 0.55 * np.sin(elevation))

    noise = 0.5 * depth_noise                                     # after the median filter
    cov = np.cov(xy.T) - noise ** 2 * np.outer(view, view)
    eig, vec = np.linalg.eigh(cov)
    axis = vec[:, 1]
    s = (xy - xy.mean(axis=0)) @ axis
    s0, s1 = np.percentile(s, [1, 99])
    length = s1 - s0 + pixel * abs(axis @ side)
    long = length > 2.2 * height and eig[1] > 4 * max(eig[0], 1e-9)
    if inst.label in CLASSES:                                      # a recognised class beats the measured shape
        long = CLASSES[inst.label].kind == 'cylinder'
    if long:
        normal = np.array([-axis[1], axis[0]])
        centre = xy.mean(axis=0) + axis * (s0 + s1) / 2 + normal * (normal @ view) * offset * height / 2
        size, yaw = (length, height, height), float(np.arctan2(axis[1], axis[0]))
        label = ELONGATED
        yaw_std = float(np.hypot(0.03, depth_noise / length))
    else:
        w = (rel @ side)
        w0, w1 = np.percentile(w, [1, 99])
        width = w1 - w0 + pixel
        depth = min(width, height)
        along = (rel @ view).mean() + offset * depth / 2
        centre = cam.t[:2] + view * along + side * (w0 + w1) / 2
        low = h < 0.8 * height                                    # sides only, not the top
        yaw = corner_yaw(xy[low] if low.sum() >= 12 else xy, view, noise)
        size, label, yaw_std = (width, width, height), COMPACT, 0.35
    return Detection(np.array([centre[0], centre[1], height / 2]), np.array(size, float), yaw, inst.label or label,
                     inst.score, position_covariance(view, distance), yaw_std, int(rows.size))


def detect(segmenter, frame: Frame, depth_noise=0.005) -> list:
    found = (localise(frame, m, depth_noise) for m in segmenter.segment(frame))
    return [d for d in found if d is not None]

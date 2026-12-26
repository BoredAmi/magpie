"""Exact depth and instance masks of the simulated objects by ray casting, no ROS imports.

Used for automatic labels (dataset), for deciding which objects were visible (evaluation) and for synthetic
depth images in the unit tests.
"""
import numpy as np

from jgb_rover_objects.camera_core import Camera
from jgb_rover_objects.objects_core import ObjectPose


def _hit_box(o, d, half):
    with np.errstate(divide='ignore', invalid='ignore'):
        a, b = (-half - o) / d, (half - o) / d
    near, far = np.minimum(a, b).max(axis=-1), np.maximum(a, b).min(axis=-1)
    return np.where((near <= far) & (near > 0), near, np.inf)


def _hit_quadric(o, d, r):
    """Nearest hit with x^2 + ... = r^2 over the given components."""
    a, b, c = (d * d).sum(-1), (d * o).sum(-1), (o * o).sum(-1) - r * r
    disc = b * b - a * c
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (-b - np.sqrt(disc)) / a
    return np.where((disc >= 0) & (t > 0), t, np.inf)


def _hit_cylinder(o, d, r, half_length):
    """Closed cylinder with its axis along x."""
    side = _hit_quadric(o[1:], d[..., 1:], r)
    with np.errstate(invalid='ignore'):
        side = np.where(np.abs(o[0] + side * d[..., 0]) <= half_length, side, np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        cap = (-np.sign(d[..., 0]) * half_length - o[0]) / d[..., 0]
        yz = o[1:] + cap[..., None] * d[..., 1:]
        cap = np.where((cap > 0) & ((yz * yz).sum(-1) <= r * r), cap, np.inf)
    return np.minimum(side, cap)


def object_depth(cam: Camera, obj: ObjectPose) -> np.ndarray:
    """(H, W) optical depth of one object, inf where it is not hit. Occlusion is not considered."""
    out = np.full((cam.height, cam.width), np.inf)
    # Only rays near the object: bounding sphere, projected.
    u, v, z = (float(a[0]) for a in cam.project(obj.position))
    r = float(np.linalg.norm(obj.cls.size)) / 2
    if z < 1.5 * r:
        return out
    pad = 1.6 * cam.K[0, 0] * r / (z - r) + 2
    c0, c1 = max(0, int(u - pad)), min(cam.width, int(u + pad) + 2)
    r0, r1 = max(0, int(v - pad)), min(cam.height, int(v + pad) + 2)
    if c0 >= c1 or r0 >= r1:
        return out
    d = cam.dirs[r0:r1, c0:c1].astype(np.float64) @ obj.R          # rays in the object frame
    o = (cam.t - obj.position) @ obj.R
    s = np.array(obj.cls.size)
    if obj.cls.kind == 'box':
        t = _hit_box(o, d, s / 2)
    elif obj.cls.kind == 'sphere':
        t = _hit_quadric(o, d, s[0] / 2)
    else:
        t = _hit_cylinder(o, d, s[1] / 2, s[0] / 2)
    out[r0:r1, c0:c1] = t
    return out


def render(cam: Camera, objects, floor=True, boxes=()):
    """Depth image and index image (-1 = no object) of the objects on a floor at z = 0.
    boxes: (centre, size) of axis-aligned furniture, only for synthetic test scenes."""
    depth = np.full((cam.height, cam.width), np.inf)
    index = np.full(depth.shape, -1)
    if floor:
        with np.errstate(divide='ignore'):
            t = -cam.t[2] / cam.dirs[..., 2].astype(np.float64)
        depth = np.where(t > 0, t, np.inf)
    for centre, size in boxes:
        depth = np.minimum(depth, _hit_box(cam.t - np.asarray(centre, float), cam.dirs.astype(np.float64),
                                           np.asarray(size, float) / 2))
    for i, obj in enumerate(objects):
        t = object_depth(cam, obj)
        nearer = t < depth
        depth[nearer], index[nearer] = t[nearer], i
    return depth, index


def visible_masks(cam: Camera, objects, depth: np.ndarray, tolerance=0.03):
    """For every object (visible mask, full silhouette mask) given the measured depth image: a silhouette
    pixel is visible unless something nearer was measured there or another object covers it."""
    _, index = render(cam, objects, floor=False)
    out = []
    for i, obj in enumerate(objects):
        own = object_depth(cam, obj)
        full = np.isfinite(own)
        with np.errstate(invalid='ignore'):
            seen = full & (index == i) & (np.abs(depth - own) < tolerance)
        out.append((seen, full))
    return out

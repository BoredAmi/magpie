"""Where objects and the robot can stand in a world, no ROS imports.

Free floor is computed from the collision shapes in the world SDF and limited to the area connected with a
start point, so that nothing ends up inside furniture or outside the walls.
"""
import cv2
import numpy as np

from jgb_rover_bringup.world_geometry import load_world, rasterize, raycast


class FreeSpace:
    def __init__(self, sdf_path, start=(0.0, 0.0), resolution=0.02):
        self.boxes, self.circles = load_world(sdf_path)
        self.res = resolution
        pts = np.vstack([b.corners() for b in self.boxes] + [[[c.x, c.y]] for c in self.circles])
        self.origin = pts.min(axis=0) - 0.2
        shape = tuple(np.ceil((pts.max(axis=0) + 0.2 - self.origin) / resolution).astype(int)[::-1])
        occupied = rasterize(self.boxes, self.circles, resolution, self.origin, shape)
        self.distance = cv2.distanceTransform((~occupied).astype(np.uint8), cv2.DIST_L2, 5) * resolution
        self.start = start

    def _cell(self, xy):
        c = np.floor((np.asarray(xy, float) - self.origin) / self.res).astype(int)
        inside = np.all((c >= 0) & (c < self.distance.shape[::-1]))
        return (int(c[1]), int(c[0])) if inside else None

    def clearance(self, xy) -> float:
        """Distance to the nearest furniture or wall [m]."""
        c = self._cell(xy)
        return float(self.distance[c]) if c else 0.0

    def cells(self, clearance) -> np.ndarray:
        """Centres (N, 2) of the cells with this clearance that are connected with the start."""
        _, labels = cv2.connectedComponents((self.distance > clearance).astype(np.uint8), connectivity=4)
        s = labels[self._cell(self.start)]
        if s == 0:
            raise ValueError(f'the start {self.start} is not free with {clearance} m clearance')
        r, c = np.nonzero(labels == s)
        return self.origin + (np.column_stack([c, r]) + 0.5) * self.res

    def line_of_sight(self, a, b) -> bool:
        d = np.asarray(b, float) - a
        dist = float(np.hypot(*d))
        return bool(np.isinf(raycast(self.boxes, self.circles, a[0], a[1],
                                     np.array([np.arctan2(d[1], d[0])]), dist)[0]))


def sample_objects(space: FreeSpace, rng, n, clearance=0.12, separation=0.25, keep_clear=((0.0, 0.0, 0.35),)):
    """n random floor positions (x, y, yaw). keep_clear: circles (x, y, r) without objects, e.g. the robot."""
    cells = space.cells(clearance)
    out = []
    for _ in range(200 * n):
        p = cells[rng.integers(len(cells))] + rng.uniform(-0.5, 0.5, 2) * space.res
        if (all(np.hypot(*(p - q[:2])) >= separation for q in out)
                and all(np.hypot(p[0] - x, p[1] - y) >= r for x, y, r in keep_clear)):
            out.append((float(p[0]), float(p[1]), float(rng.uniform(-np.pi, np.pi))))
            if len(out) == n:
                return out
    raise RuntimeError(f'no room for {n} objects (found {len(out)})')


def sample_viewpoint(space: FreeSpace, rng, target, objects, distance=(0.45, 1.6), bearing=0.45,
                     robot_radius=0.24, tries=500):
    """Robot pose (x, y, yaw) from which `target` is `distance` ahead and up to `bearing` rad off the centre
    line, with no furniture between and no object under the robot. None if there is no such pose."""
    target = np.asarray(target[:2], float)
    for _ in range(tries):
        d, a = rng.uniform(*distance), rng.uniform(-np.pi, np.pi)
        p = target - d * np.array([np.cos(a), np.sin(a)])
        if space.clearance(p) < robot_radius or not space.line_of_sight(p, target):
            continue
        if any(np.hypot(p[0] - o[0], p[1] - o[1]) < robot_radius + 0.08 for o in objects):
            continue
        return float(p[0]), float(p[1]), float(np.arctan2(np.sin(a - (b := rng.uniform(-bearing, bearing))),
                                                          np.cos(a - b)))
    return None

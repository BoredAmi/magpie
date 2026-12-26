"""Object memory: one Kalman filter per object in the map frame, no ROS imports.

Every detection either updates the track it fits (Hungarian assignment, Mahalanobis gate) or starts a new one.
Each track also carries a probability that it exists: it rises with every sighting and falls when the object
should have been visible but was not detected. Only tracks above `confirm` are reported, those below `drop`
are deleted (false detections, and objects that were taken away).
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment

from jgb_rover_objects.camera_core import Camera


@dataclass
class MemoryConfig:
    gate: float = 11.34                  # chi-square, 3 degrees of freedom, 99 %
    max_jump: float = 0.12               # m, never match further than this
    merge_distance: float = 0.025        # m, two tracks this close are one object
    pose_noise: float = 0.01             # m, robot pose error added to every measurement
    drift: float = 0.0005                # m / sqrt(s), objects do not move but the map does a little
    min_std: float = 0.004               # m, systematic errors do not average out
    p_detect_near: float = 0.9           # chance to detect a visible object up to near_range ...
    p_detect_far: float = 0.5            # ... and at max_range
    near_range: float = 1.2              # m from the camera
    max_range: float = 1.8               # beyond this a missing detection says nothing
    p_false: float = 0.1                 # chance that a detection is a false one
    p_start: float = 0.3
    confirm: float = 0.95
    min_hits: int = 3
    drop: float = 0.05
    p_max: float = 0.999                 # keeps the memory able to forget


@dataclass
class Track:
    id: int
    x: np.ndarray                        # (3,) position in the map
    P: np.ndarray                        # (3, 3)
    size: np.ndarray
    logit: float
    stamp: float                         # s, last sighting
    hits: int = 1
    labels: dict = field(default_factory=dict)         # label -> summed score
    # Yaw as sums of unit vectors at 2 and at 4 times the angle, because it repeats after 180 or 90 degrees.
    axis: np.ndarray = field(default_factory=lambda: np.zeros((2, 2)))

    @property
    def label(self) -> str:
        return max(self.labels, key=self.labels.get)

    @property
    def yaw(self) -> float:
        """Long axis, or a side of the square if there is no long axis."""
        k = 0 if self.size[0] > 1.5 * self.size[1] else 1
        return float(np.arctan2(self.axis[k, 1], self.axis[k, 0])) / (2, 4)[k]

    @property
    def probability(self) -> float:
        return float(1 / (1 + np.exp(-self.logit)))


def logit(p: float) -> float:
    return float(np.log(p / (1 - p)))


def should_be_visible(point, camera: Camera, depth: np.ndarray, max_range: float, radius=0.0, border=12,
                      tolerance=0.04):
    """True if a small object at `point` (same frame as the camera pose) lies completely inside the image, in
    range, and nothing nearer was measured in front of it. Without a depth measurement there the answer is False.
    radius [m]: half its length. The detector ignores objects that touch the border, so that is not a miss."""
    u, v, z = (float(a[0]) for a in camera.project(point))
    if z < 0.2 + radius or np.hypot(*(np.asarray(point)[:2] - camera.t[:2])) > max_range:
        return False
    c, r = int(round(u)), int(round(v))
    border = border + camera.K[0, 0] * radius / z
    if not (border <= c < camera.width - border and border <= r < camera.height - border):
        return False
    patch = depth[r - 2:r + 3, c - 2:c + 3]
    patch = patch[np.isfinite(patch)]
    return patch.size >= 5 and float(np.median(patch)) > z - tolerance


class ObjectMemory:
    def __init__(self, config: MemoryConfig = None):
        self.cfg = config or MemoryConfig()
        self.tracks = []
        self.next_id = 1
        self.stamp = None

    def confirmed(self) -> list:
        c = self.cfg
        return [t for t in self.tracks if t.hits >= c.min_hits and t.logit >= logit(c.confirm)]

    def update(self, detections, stamp: float, camera: Camera = None, depth: np.ndarray = None):
        """detections (localise_core.Detection) and camera in the map frame, all from one picture.
        Without camera and depth nothing is ever counted as missed."""
        c = self.cfg
        dt = 0.0 if self.stamp is None else max(0.0, stamp - self.stamp)
        self.stamp = stamp
        for t in self.tracks:
            t.P = t.P + np.eye(3) * c.drift ** 2 * dt

        matched = self._associate(detections)
        for i, t in enumerate(self.tracks):
            if i in matched:
                self._correct(t, detections[matched[i]], stamp)
            elif camera is not None and should_be_visible(t.x, camera, depth, c.max_range,
                                                               0.5 * float(np.hypot(*t.size[:2]))):
                rng = float(np.hypot(*(t.x[:2] - camera.t[:2])))
                f = np.clip((rng - c.near_range) / (c.max_range - c.near_range), 0, 1)
                p = c.p_detect_near + f * (c.p_detect_far - c.p_detect_near)
                t.logit += float(np.log((1 - p) / (1 - c.p_false)))
        used = set(matched.values())
        for j, d in enumerate(detections):
            if j not in used:
                self.tracks.append(self._start(d, stamp))
        self.tracks = [t for t in self.tracks if t.logit > logit(c.drop)]
        self._merge()

    def _noise(self, d):
        return d.covariance + np.eye(3) * self.cfg.pose_noise ** 2

    def _associate(self, detections) -> dict:
        """{track index: detection index}"""
        if not self.tracks or not detections:
            return {}
        big = 1e6
        cost = np.full((len(self.tracks), len(detections)), big)
        for i, t in enumerate(self.tracks):
            for j, d in enumerate(detections):
                e = d.position - t.x
                m = float(e @ np.linalg.solve(t.P + self._noise(d), e))
                if m < self.cfg.gate and np.hypot(e[0], e[1]) < self.cfg.max_jump:
                    cost[i, j] = m
        return {int(i): int(j) for i, j in zip(*linear_sum_assignment(cost)) if cost[i, j] < big}

    def _start(self, d, stamp) -> Track:
        t = Track(self.next_id, np.array(d.position, float), self._noise(d), np.array(d.size, float),
                  logit(self.cfg.p_start), stamp, hits=0)
        self.next_id += 1
        self._sighting(t, d, stamp)
        return t

    def _sighting(self, t: Track, d, stamp):
        c = self.cfg
        t.hits += 1
        t.stamp = stamp
        t.size = t.size + (d.size - t.size) / min(t.hits, 20)
        t.labels[d.label] = t.labels.get(d.label, 0.0) + d.score
        t.axis = t.axis + np.array([[np.cos(m * d.yaw), np.sin(m * d.yaw)] for m in (2, 4)]) / max(d.yaw_std, 0.02) ** 2
        # A weak detection is weak evidence. 0.5 / 0.5 would leave the probability unchanged.
        gain = np.log(c.p_detect_near / c.p_false) * float(np.clip(d.score, 0.05, 1.0))
        t.logit = min(t.logit + gain, logit(c.p_max))

    def _correct(self, t: Track, d, stamp):
        S = t.P + self._noise(d)
        K = t.P @ np.linalg.inv(S)
        t.x = t.x + K @ (d.position - t.x)
        I_K = np.eye(3) - K
        t.P = I_K @ t.P @ I_K.T + K @ self._noise(d) @ K.T
        t.P += np.diag(np.maximum(0.0, self.cfg.min_std ** 2 - np.diag(t.P)))
        self._sighting(t, d, stamp)

    def _merge(self):
        """Fuse tracks of the same object; the one with more sightings keeps its id."""
        order = sorted(self.tracks, key=lambda t: (-t.hits, t.id))
        kept = []
        for t in order:
            twin = next((k for k in kept if np.hypot(*(k.x[:2] - t.x[:2])) < self.cfg.merge_distance), None)
            if twin is None:
                kept.append(t)
                continue
            Wa, Wb = np.linalg.inv(twin.P), np.linalg.inv(t.P)
            twin.P = np.linalg.inv(Wa + Wb)
            twin.x = twin.P @ (Wa @ twin.x + Wb @ t.x)
            twin.logit, twin.hits = max(twin.logit, t.logit), twin.hits + t.hits
            twin.stamp, twin.axis = max(twin.stamp, t.stamp), twin.axis + t.axis
            for k, v in t.labels.items():
                twin.labels[k] = twin.labels.get(k, 0.0) + v
        self.tracks = sorted(kept, key=lambda t: t.id)

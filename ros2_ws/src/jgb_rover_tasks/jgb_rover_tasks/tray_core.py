"""The drop-off tray: sizes, and where it is from sightings of its marker (no ROS imports).

Tray frame: on the floor, in the middle of the outer front wall, +x into the tray. The robot stands in front of it
looking along +x. The marker is on the front wall and low, because the camera is tilted 25 deg down: the real
colour camera sees nothing higher than about 11 cm at 1 m.
"""
import math

import numpy as np

from jgb_rover_manipulation.collision_core import box

DEPTH, WIDTH, HEIGHT, WALL = 0.17, 0.20, 0.11, 0.003      # m, outer
MARKER_ID, MARKER_SIZE, MARKER_Z = 10, 0.08, 0.055       # m, black square; centre above the floor
DROP_X = 0.08                                            # m behind the front wall
MARKER_FRAME = f'tray_marker_{MARKER_ID}'


def walls():
    """(name, size, centre) of the floor and the four walls in the tray frame."""
    d, w, h, t = DEPTH, WIDTH, HEIGHT, WALL
    return [('floor', (d, w, t), (d / 2, 0, t / 2)),
            ('front', (t, w, h), (t / 2, 0, h / 2)), ('back', (t, w, h), (d - t / 2, 0, h / 2)),
            ('left', (d, t, h), (d / 2, w / 2 - t / 2, h / 2)), ('right', (d, t, h), (d / 2, -w / 2 + t / 2, h / 2))]


def tray_shapes(x, y, yaw):
    """Collision boxes with the tray frame at (x, y, yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [box('tray_' + n, size, (x + c * p[0] - s * p[1], y + s * p[0] + c * p[1], p[2]), yaw)
            for n, size, p in walls()]


def inside(point, x, y, yaw, margin=0.0) -> bool:
    dx, dy = point[0] - x, point[1] - y
    u, v = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
    return -margin < u < DEPTH + margin and abs(v) < WIDTH / 2 + margin


def pose_from_marker(R, t):
    """Tray (x, y, yaw) from the marker's rotation and position (marker z axis = out of the front wall).
    None if it does not look like the tray: marker not upright or at the wrong height."""
    normal = R[:, 2]
    if abs(normal[2]) > 0.35 or abs(t[2] - MARKER_Z) > 0.05:
        return None
    return np.array([t[0], t[1], math.atan2(-normal[1], -normal[0])])


class TrayTrack:
    """Average of the sightings. Near ones count more: size and angle of the marker are then measured better."""

    def __init__(self):
        self.weight, self.xy, self.turn, self.seen = 0.0, np.zeros(2), 0j, 0

    def add(self, pose, distance):
        if self.seen and np.hypot(*(pose[:2] - self.xy)) > 0.25:      # it was moved
            self.weight, self.seen, self.turn = 0.0, 0, 0j
        w = 1.0 / max(distance, 0.25) ** 4
        self.weight = min(self.weight, 20 * w) + w
        a = w / self.weight
        self.xy = self.xy + a * (pose[:2] - self.xy)
        self.turn += a * (np.exp(1j * pose[2]) - self.turn)
        self.seen += 1

    @property
    def pose(self):
        return np.array([*self.xy, float(np.angle(self.turn))])

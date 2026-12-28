"""Driving up to a small object until the arm can reach it (no ROS imports).

The camera follows the object until it leaves the picture about 30 cm in front of the axle; the rest is driven on
odometry. That works because the object is remembered in the odom frame, not relative to the robot.
"""
import math
from dataclasses import dataclass

import numpy as np

ELONGATED = 'elongated'
LONG = (ELONGATED, 'marker_pen')      # shape from the depth detector, class from the learned one


def wrap(a, period=2 * math.pi):
    return (a + period / 2) % period - period / 2


@dataclass
class ApproachConfig:
    stop_x: float = 0.19            # m, object in front of the axle: results/reachability recommended_stop
    tolerance: float = 0.015        # m, accepted error around that point; the arm allows 0.0225
    stop_within: float = 0.003      # m, along the driving direction
    max_v: float = 0.10             # m/s
    min_v: float = 0.02
    max_w: float = 0.5              # rad/s
    min_w: float = 0.10
    k_v: float = 1.0                # 1/s
    k_w: float = 2.0
    turn_first: float = 0.10        # rad, with a larger bearing error the robot turns in place
    turn_done: float = 0.02


TRAY_APPROACH = ApproachConfig(stop_x=0.185, tolerance=0.02)   # the tray's front wall; the camera ends at 0.135


class ObjectTrack:
    """One object in a fixed frame, averaged over the sightings; near sightings count more."""

    def __init__(self, position, size, yaw, label, distance, gate=0.08):
        self.gate, self.seen, self.weight = gate, 0, 0.0
        self.position, self.size = np.zeros(3), np.zeros(3)
        self.label = label
        self._turn = 0j
        self._add(position, size, yaw, distance)

    @property
    def period(self):
        return math.pi if self.label in LONG else math.pi / 2

    @property
    def yaw(self):
        return float(np.angle(self._turn) * self.period / (2 * math.pi))

    def _add(self, position, size, yaw, distance):
        w = 1.0 / max(distance, 0.2) ** 2
        self.weight = min(self.weight, 15 * w) + w                 # forget slowly: odometry drifts
        a = w / self.weight
        self.position = self.position + a * (np.asarray(position, float) - self.position)
        self.size = self.size + a * (np.asarray(size, float) - self.size)
        self._turn += a * (np.exp(1j * yaw * 2 * math.pi / self.period) - self._turn)
        self.seen += 1

    def update(self, position, size, yaw, label, distance) -> bool:
        """False if the sighting is too far away to be this object."""
        if np.hypot(*(np.asarray(position, float) - self.position)[:2]) > self.gate:
            return False
        if label != self.label:
            if self.seen > 5:
                return True                                        # same place, a single different opinion
            self.label, self._turn = label, 0j
        self._add(position, size, yaw, distance)
        return True


def drive_command(obj_xy, cfg: ApproachConfig, turning: bool):
    """(v, w, turning, done) for an object at obj_xy in base_footprint. `turning` is last call's answer."""
    x, y = float(obj_xy[0]), float(obj_xy[1])
    bearing = math.atan2(y, x)
    turning = abs(bearing) > (cfg.turn_done if turning else cfg.turn_first)
    if turning:
        w = min(max(cfg.k_w * abs(bearing), cfg.min_w), cfg.max_w)
        return 0.0, math.copysign(w, bearing), True, False
    ahead = x - cfg.stop_x
    if abs(ahead) <= cfg.stop_within:
        return 0.0, 0.0, False, True
    v = math.copysign(min(max(cfg.k_v * abs(ahead), cfg.min_v), cfg.max_v), ahead)
    return v, max(-cfg.max_w, min(cfg.max_w, cfg.k_w * bearing)), False, False


def in_reach(obj_xy, cfg: ApproachConfig) -> bool:
    return math.hypot(obj_xy[0] - cfg.stop_x, obj_xy[1]) <= cfg.tolerance

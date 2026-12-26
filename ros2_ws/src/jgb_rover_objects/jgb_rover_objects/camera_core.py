"""Pinhole camera with a pose, no ROS imports. Optical frame: x right, y down, z forward."""
from dataclasses import dataclass
from functools import cached_property

import numpy as np


def quat_to_matrix(x, y, z, w) -> np.ndarray:
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_matrix(yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass
class Camera:
    K: np.ndarray            # (3, 3)
    width: int
    height: int
    R: np.ndarray            # (3, 3) rotation of the optical frame in the reference frame
    t: np.ndarray            # (3,) lens position in the reference frame

    @staticmethod
    def looking_down(pitch, height, x=0.0, width=640, height_px=480, f=337.36) -> 'Camera':
        """Camera that looks along +x and `pitch` rad down (the simulated D435)."""
        c, s = np.cos(pitch), np.sin(pitch)
        R = np.column_stack([[0, -1, 0], [-s, 0, -c], [c, 0, -s]]).astype(float)
        K = np.array([[f, 0, width / 2], [0, f, height_px / 2], [0, 0, 1.0]])
        return Camera(K, width, height_px, R, np.array([x, 0.0, height]))

    @cached_property
    def dirs(self) -> np.ndarray:
        """(H, W, 3) direction of every pixel in the reference frame, scaled to 1 m of optical depth."""
        u = (np.arange(self.width) - self.K[0, 2]) / self.K[0, 0]
        v = (np.arange(self.height) - self.K[1, 2]) / self.K[1, 1]
        uu, vv = np.meshgrid(u, v)
        return (np.stack([uu, vv, np.ones_like(uu)], axis=-1) @ self.R.T).astype(np.float32)

    def moved(self, R: np.ndarray, t: np.ndarray) -> 'Camera':
        """The same camera after a rigid transform (reference frame -> new frame)."""
        return Camera(self.K, self.width, self.height, R @ self.R, R @ self.t + t)

    def project(self, points: np.ndarray):
        """Points (N, 3) -> pixel columns, rows and optical depth."""
        p = (np.atleast_2d(points) - self.t) @ self.R
        with np.errstate(divide='ignore', invalid='ignore'):
            return (self.K[0, 0] * p[:, 0] / p[:, 2] + self.K[0, 2],
                    self.K[1, 1] * p[:, 1] / p[:, 2] + self.K[1, 2], p[:, 2])


def depth_to_metres(depth: np.ndarray) -> np.ndarray:
    """16UC1 mm (RealSense) or 32FC1 m (Gazebo) -> float32 m, nan where there is no measurement."""
    scale = 1e-3 if depth.dtype == np.uint16 else 1.0
    out = depth.astype(np.float32) * np.float32(scale)
    out[~(np.isfinite(out) & (out > 0))] = np.nan
    return out

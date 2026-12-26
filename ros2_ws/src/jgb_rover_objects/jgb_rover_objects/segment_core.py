"""Interface of the object segmentation, and the learning-free baseline behind it. No ROS imports.

A Segmenter turns a Frame (depth + colour + camera pose) into instance masks. Everything after that (3D
position, size, long axis; localise_core.py) is shared. A learned model replaces the baseline by implementing
Segmenter.segment() and adding itself to SEGMENTERS; nothing else changes.
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass
from functools import cached_property

import cv2
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from jgb_rover_objects.camera_core import Camera


@dataclass
class Frame:
    """One picture. The camera pose is given in base_footprint (floor at z = 0, z up)."""
    depth: np.ndarray                    # (H, W) m, nan = no measurement
    camera: Camera
    colour: np.ndarray = None            # (H, W, 3) BGR, aligned with depth; the baseline does not need it
    refit_floor: bool = True

    @cached_property
    def smooth_depth(self) -> np.ndarray:
        """3 x 3 median: less noise, edges stay where they are."""
        d = cv2.medianBlur(np.nan_to_num(self.depth, nan=0.0), 3)
        d[(d <= 0) | np.isnan(self.depth)] = np.nan
        return d

    @cached_property
    def points(self) -> np.ndarray:
        """(H, W, 3) smoothed points in base_footprint."""
        return self.camera.dirs * self.smooth_depth[..., None] + self.camera.t.astype(np.float32)

    @cached_property
    def floor(self) -> np.ndarray:
        """(a, b, c) of the measured floor z = a x + b y + c. Corrects small errors of the camera pose; stays
        (0, 0, 0) if there is too little floor or if the correction would be implausibly large."""
        p = self.points[::4, ::4].reshape(-1, 3).astype(np.float64)
        p = p[np.isfinite(p[:, 2]) & (np.hypot(p[:, 0], p[:, 1]) < 2.0)]
        coef = np.zeros(3)
        for band in (0.03, 0.012, 0.008):
            near = np.abs(p[:, 2] - p[:, :2] @ coef[:2] - coef[2]) < band
            if near.sum() < 500:
                return np.zeros(3)
            q = p[near]
            coef = np.linalg.lstsq(np.column_stack([q[:, :2], np.ones(len(q))]), q[:, 2], rcond=None)[0]
        ok = np.hypot(coef[0], coef[1]) < 0.035 and abs(coef[2]) < 0.015
        return coef if ok else np.zeros(3)

    @cached_property
    def heights(self) -> np.ndarray:
        """(H, W) height of every pixel above the floor."""
        p = self.points
        if not self.refit_floor:
            return p[..., 2]
        a, b, c = self.floor
        return (p[..., 2] - a * p[..., 0] - b * p[..., 1] - c).astype(np.float32)


@dataclass
class InstanceMask:
    mask: np.ndarray                     # (H, W) bool
    label: str = ''                      # class; '' = not known, the shape decides (localise_core.py)
    score: float = 1.0


class Segmenter(ABC):
    @abstractmethod
    def segment(self, frame: Frame) -> list:
        """Return one InstanceMask per object."""


@dataclass
class DepthClusterConfig:
    min_height: float = 0.008            # m, lowest object top
    max_height: float = 0.10             # m, anything taller is furniture or a wall
    structure_height: float = 0.30       # m, points up to here count as standing on the floor (not a table top)
    max_extent: float = 0.20             # m, largest horizontal size
    max_range: float = 2.0               # m from the camera, horizontal
    wall_margin: float = 0.025           # m around furniture in which nothing is reported
    depth_noise: float = 0.005           # m, one sigma of a single depth pixel
    min_width: float = 0.015             # m, together with min_height the smallest area that is trusted
    min_pixels: int = 12


class DepthClusterSegmenter(Segmenter):
    """Things that stick out of the floor, are small, and are not the foot of something tall."""
    CELL = 0.01                          # m, bird's-eye grid for the furniture

    def __init__(self, config: DepthClusterConfig = None):
        self.cfg = config or DepthClusterConfig()

    def segment(self, frame: Frame) -> list:
        c, h, p, cam = self.cfg, frame.heights, frame.points, frame.camera
        rel = p[..., :2] - cam.t[:2].astype(np.float32)
        with np.errstate(invalid='ignore'):
            dist = np.hypot(rel[..., 0], rel[..., 1])
            in_range = dist < c.max_range + c.max_extent
            # Height noise of a floor pixel: depth noise times the slope of the ray, halved by the median.
            low = np.maximum(0.6 * c.min_height, 1.5 * c.depth_noise * np.abs(cam.dirs[..., 2]))
            above = in_range & (h > low)
            tall = above & (h > c.max_height) & (h < c.structure_height)
            cand = above & (h <= c.max_height)
        n = int(np.ceil(2 * (c.max_range + c.max_extent + 0.2) / self.CELL))
        cell = ((np.nan_to_num(rel) + n * self.CELL / 2) / self.CELL).astype(np.int32)
        cell = np.clip(cell, 0, n - 1)
        structure = np.zeros((n, n), np.uint8)
        structure[cell[..., 1][tall], cell[..., 0][tall]] = 1
        k = int(round(c.wall_margin / self.CELL * 2)) | 1
        structure = cv2.dilate(structure, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
        cand &= structure[cell[..., 1], cell[..., 0]] == 0
        if cand.sum() < c.min_pixels:
            return []

        out = []
        measured = np.isfinite(frame.smooth_depth)
        rows, cols = np.nonzero(cand)
        labels = self._cluster(cand, frame.smooth_depth, dist)
        order = np.argsort(labels, kind='stable')
        for idx in np.split(order, np.nonzero(np.diff(labels[order]))[0] + 1):
            if idx.size < c.min_pixels:
                continue
            r, q = rows[idx], cols[idx]
            if any(self._unknown_beside(measured, r, q, side) for side in ('left', 'right', 'up')):
                continue                                         # may be the foot of furniture that goes on there
            score = self._judge(h[r, q], p[r, q], dist[r, q], cam)
            if self._unknown_beside(measured, r, q, 'down'):
                score *= 0.4                                     # too close: cut off, so the position is wrong
            if score > 0:
                mask = np.zeros(cand.shape, bool)
                mask[r, q] = True
                out.append(InstanceMask(mask, '', score))
        return out

    def _cluster(self, cand, depth, dist):
        """Connected pixels without a jump in depth. The allowed step grows with the range, because one image
        row on a flat top covers more and more depth."""
        index = np.full(cand.shape, -1, np.int64)
        index[cand] = np.arange(cand.sum())
        step = 0.02 + 0.02 * np.nan_to_num(dist) ** 2
        a_all, b_all = [], []
        H, W = cand.shape
        for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
            a = (slice(0, H - dr), slice(max(0, -dc), W - max(0, dc)))
            b = (slice(dr, H), slice(max(0, dc), W - max(0, -dc)))
            with np.errstate(invalid='ignore'):
                link = cand[a] & cand[b] & (np.abs(depth[a] - depth[b]) < step[a])
            a_all.append(index[a][link])
            b_all.append(index[b][link])
        a, b = np.concatenate(a_all), np.concatenate(b_all)
        n = int(cand.sum())
        return connected_components(coo_matrix((np.ones(a.size, np.int8), (a, b)), shape=(n, n)), directed=False)[1]

    @staticmethod
    def _unknown_beside(measured, rows, cols, side, reach=(4, 12), share=0.1) -> bool:
        """True if nothing was measured `reach` pixels away on this side of the cluster: the end of the picture, or
        too close for the depth camera. Narrow gaps are normal, a stereo camera has them next to every object."""
        if side in ('up', 'down'):
            measured, rows, cols = measured.T, cols, rows
        step = -1 if side in ('left', 'up') else 1
        n, w = measured.shape
        edge = np.full(n, -1 if step > 0 else w)                 # outermost cluster pixel per row
        (np.maximum if step > 0 else np.minimum).at(edge, rows, cols)
        lines = np.unique(rows)
        seen = np.zeros(lines.size, bool)
        for i in range(reach[0], reach[1] + 1):
            c = edge[lines] + step * i
            ok = (c >= 0) & (c < w)
            seen[ok] |= measured[lines[ok], c[ok]]
        return bool(np.mean(~seen) > share)

    def _judge(self, h, p, dist, cam) -> float:
        """0 = not an object, else a confidence. It is a rule of thumb, not a calibrated probability."""
        c = self.cfg
        top = float(np.percentile(h, 95))
        if not c.min_height <= top <= c.max_height or np.median(dist) > c.max_range:
            return 0.0
        if np.linalg.norm(np.percentile(p[:, :2], 97, axis=0) - np.percentile(p[:, :2], 3, axis=0)) > c.max_extent:
            return 0.0
        pixel = float(np.median(dist)) / cam.K[0, 0]             # m per pixel at this range
        if h.size < 0.5 * c.min_height * c.min_width / pixel ** 2:   # near by even the smallest object is large
            return 0.0
        if np.percentile(h, 5) > 0.02 + 2 * pixel:               # hangs in the air
            return 0.0
        size = 1.0 - np.exp(-h.size / 25.0)
        height = min(1.0, top / (2 * c.min_height))
        return float(size * height)


SEGMENTERS = {'depth_cluster': DepthClusterSegmenter}

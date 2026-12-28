"""Learned segmentation of the small objects from the colour picture, no ROS imports.

The network (learning/detector) gives every pixel a class. Depth is used only for range and for plausibility
checks (measured at all, not flat on the floor, not high on a wall), so its noise hardly matters. Runs in OpenCV's own network module.
"""
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from jgb_rover_objects.objects_core import CLASSES
from jgb_rover_objects.segment_core import Frame, InstanceMask, Segmenter

NAMES = tuple(CLASSES)                   # network outputs 1, 2, 3; output 0 is the background


def default_model() -> str:
    beside = Path(__file__).resolve().parent.parent / 'networks' / 'floor_objects.onnx'      # source tree
    if beside.exists():
        return str(beside)
    from ament_index_python.packages import get_package_share_directory
    return str(Path(get_package_share_directory('jgb_rover_objects')) / 'networks' / 'floor_objects.onnx')


@dataclass
class LearnedConfig:
    model: str = ''                      # ONNX file, '' = the one in this package
    min_probability: float = 0.5         # of "some object", per pixel
    min_pixels: int = 12
    min_measured: float = 0.3            # share of the pixels with depth; else only floor at the rim is measured
    max_range: float = 2.0               # m from the camera, horizontal
    max_height: float = 0.10             # m, median height of the pixels: a picture on the wall is no object
    min_top: float = 0.005               # m, 80 % point of the heights: a dark gap in the floor is no object


class LearnedSegmenter(Segmenter):
    def __init__(self, config: LearnedConfig = None):
        self.cfg = config or LearnedConfig()
        self.net = cv2.dnn.readNetFromONNX(self.cfg.model or default_model())

    def probabilities(self, colour: np.ndarray) -> np.ndarray:
        """BGR picture -> (4, H, W)"""
        H, W = colour.shape[:2]
        h, w = -(-H // 16) * 16, -(-W // 16) * 16                  # the network needs multiples of 16
        img = cv2.copyMakeBorder(colour, 0, h - H, 0, w - W, cv2.BORDER_REPLICATE)
        self.net.setInput(cv2.dnn.blobFromImage(img, 1 / 255.0, swapRB=True))
        logits = self.net.forward()[0]
        logits = np.stack([cv2.resize(x, (w, h), interpolation=cv2.INTER_LINEAR) for x in logits])[:, :H, :W]
        e = np.exp(logits - logits.max(axis=0))
        return e / e.sum(axis=0)

    def segment(self, frame: Frame) -> list:
        if frame.colour is None:
            raise ValueError('the learned segmenter needs the colour picture')
        c = self.cfg
        p = self.probabilities(frame.colour)
        some = 1.0 - p[0]
        n, labels, stats, _ = cv2.connectedComponentsWithStats((some > c.min_probability).astype(np.uint8),
                                                               connectivity=8)
        H, W = some.shape
        out = []
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < c.min_pixels:
                continue
            box = np.s_[y:y + h, x:x + w]
            m = labels[box] == i
            pts = frame.points[box][m]
            ok = np.isfinite(pts[:, 2])
            if ok.sum() < max(6, c.min_measured * area):
                continue
            heights = frame.heights[box][m][ok]
            if (np.median(heights) > c.max_height or np.percentile(heights, 80) < c.min_top
                    or np.median(np.hypot(*(pts[ok, :2] - frame.camera.t[:2]).T)) > c.max_range):
                continue
            votes = p[1:, y:y + h, x:x + w][:, m].sum(axis=1)
            score = float(some[box][m].mean())
            if x == 0 or y == 0 or x + w == W or y + h == H or self._cut_off(frame, x, y + h, w):
                score *= 0.4                                     # cut off, so the position is wrong
            mask = np.zeros((H, W), bool)
            mask[box] = m
            out.append(InstanceMask(mask, NAMES[int(votes.argmax())], score))
        return out

    @staticmethod
    def _cut_off(frame, x, below, w) -> bool:
        """True if no depth at all was measured below the object: it is too close for the depth camera."""
        return below + 3 < frame.depth.shape[0] and not np.isfinite(frame.depth[below + 3:, x:x + w]).any()

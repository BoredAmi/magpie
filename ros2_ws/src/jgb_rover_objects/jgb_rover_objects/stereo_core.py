"""Make the clean simulated depth look like a stereo camera's, no ROS imports.

Gazebo adds independent noise to every pixel and has perfect edges. A stereo camera such as the D435i instead has
  - disparity noise that is similar in neighbouring pixels: the error grows with the square of the distance,
  - edges that are off by a few pixels, because the matching window covers object and background at once,
  - no depth in a strip left of every nearer thing (seen by one of its two cameras only),
  - holes where the surface has no texture or reflects.
The amounts below are assumptions of a plausible size, NOT measured on our camera. Replace them once there are
recordings of the real one.
"""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class StereoConfig:
    baseline: float = 0.050              # m, D435 data sheet
    disparity_noise: float = 0.12        # pixels, one sigma
    correlation: float = 2.5             # pixels, size of the noise patches (sigma of the blur)
    edge_shift: float = 1.2              # pixels, one sigma
    hole_share: float = 0.04             # share of the picture without depth, besides the shadows
    hole_size: float = 4.0               # pixels, sigma of the blur that makes the holes

    def scaled(self, k: float) -> 'StereoConfig':
        return StereoConfig(self.baseline, k * self.disparity_noise, self.correlation, k * self.edge_shift,
                            k * self.hole_share, self.hole_size)


def _smooth_noise(rng, shape, sigma) -> np.ndarray:
    """Gaussian noise with standard deviation 1 that is similar within about sigma pixels."""
    n = cv2.GaussianBlur(rng.normal(size=shape).astype(np.float32), (0, 0), sigma)
    return n / n.std()


def _near_edges(disparity, step=3, jump=0.4) -> np.ndarray:
    """True close to jumps in depth. The disparity of any flat surface changes evenly over the picture, also that of
    the floor, so only bends and jumps have a second difference."""
    d = cv2.copyMakeBorder(disparity.astype(np.float32), step, step, step, step, cv2.BORDER_REPLICATE)
    mid, s = d[step:-step, step:-step], step
    bend = np.maximum(np.abs(d[s:-s, 2 * s:] + d[s:-s, :-2 * s] - 2 * mid),
                      np.abs(d[2 * s:, s:-s] + d[:-2 * s, s:-s] - 2 * mid))
    return cv2.dilate((bend > jump).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0


def degrade(depth: np.ndarray, focal: float, rng, cfg: StereoConfig = None) -> np.ndarray:
    """(H, W) depth in m, nan = nothing measured -> the same with stereo errors."""
    c = cfg or StereoConfig()
    H, W = depth.shape
    # Remove the independent noise of the simulator first.
    z = cv2.medianBlur(np.nan_to_num(depth, nan=0.0).astype(np.float32), 5)
    cols, rows = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    fb = focal * c.baseline
    if c.edge_shift > 0:
        with np.errstate(divide='ignore'):
            edges = _near_edges(np.where(z > 0, fb / z, 0.0))
        moved = cv2.remap(z, cols + c.edge_shift * _smooth_noise(rng, (H, W), 4),
                          rows + c.edge_shift * _smooth_noise(rng, (H, W), 4), cv2.INTER_NEAREST,
                          borderMode=cv2.BORDER_REPLICATE)
        z = np.where(edges, moved, z)
    with np.errstate(divide='ignore'):
        disparity = np.where(z > 0, fb / z, 0.0)
    # Column u of the left picture lies at u - disparity in the right one. It is hidden there if something further
    # right in the left picture lands at the same place or further left.
    right = np.where(disparity > 0, cols - disparity, np.inf)
    nearest = np.minimum.accumulate(right[:, ::-1], axis=1)[:, ::-1]
    shadow = right > nearest + 0.75
    noisy = disparity + c.disparity_noise * _smooth_noise(rng, (H, W), c.correlation)
    out = np.where((disparity > 0) & (noisy > 0.2), fb / np.maximum(noisy, 0.2), np.nan)
    out[shadow | np.isnan(depth) & (z <= 0)] = np.nan
    if c.hole_share > 0:
        n = _smooth_noise(rng, (H, W), c.hole_size)
        out[n > np.quantile(n, 1 - c.hole_share)] = np.nan
    return out.astype(np.float32)

"""The stereo errors that are added to simulated depth."""
import numpy as np

from jgb_rover_objects.camera_core import Camera
from jgb_rover_objects.render_core import render
from jgb_rover_objects.stereo_core import StereoConfig, degrade

CAM = Camera.looking_down(0.436, 0.1775, 0.131)
F = CAM.K[0, 0]


def wall(z, near=None):
    d = np.full((240, 320), z, np.float32)
    if near:
        d[80:160, 140:180] = near
    return d


def test_error_grows_with_the_square_of_the_distance():
    cfg = StereoConfig(edge_shift=0, hole_share=0)
    std = [np.nanstd(degrade(wall(z), F, np.random.default_rng(0), cfg)) for z in (1.0, 2.0)]
    assert 0.8 * cfg.disparity_noise / (F * cfg.baseline) < std[0] < 1.2 * cfg.disparity_noise / (F * cfg.baseline)
    assert 3.5 < std[1] / std[0] < 4.6


def test_shadow_is_left_of_the_near_thing_only():
    cfg = StereoConfig(disparity_noise=0, edge_shift=0, hole_share=0)
    out = np.isnan(degrade(wall(2.0, near=0.5), F, np.random.default_rng(0), cfg))
    width = F * cfg.baseline * (1 / 0.5 - 1 / 2.0)                 # difference of the disparities
    assert abs(out[120, :140].sum() - width) < 3
    assert out[120, 140 - 5:140].all() and not out[120, 145:].any()
    assert not out[20].any()


def test_same_seed_same_picture_and_share_of_holes():
    z, _ = render(CAM, [])
    z = np.where(z < 8, z, np.nan).astype(np.float32)
    a, b = (degrade(z, F, np.random.default_rng(4)) for _ in range(2))
    assert np.array_equal(a, b, equal_nan=True)
    floor = z < 1.5
    assert 0.01 < np.isnan(a[floor]).mean() < 0.12
    assert np.isnan(a[np.isnan(z)]).mean() > 0.97


def test_floor_stays_flat_but_edges_move():
    """Shifted edges must not tilt or bend the floor itself, or every bump would look like an object."""
    cfg = StereoConfig(disparity_noise=0, hole_share=0, edge_shift=1.2)
    z, _ = render(CAM, [])
    z = np.where(z < 3, z, np.nan).astype(np.float32)
    out = degrade(z, F, np.random.default_rng(0), cfg)
    inside = z < 1.8
    assert np.nanmax(np.abs(out - z)[inside]) < 5e-3
    d = wall(2.0, near=0.5)
    out = degrade(d, F, np.random.default_rng(0), cfg)
    assert (out[78:162, 178:183] != d[78:162, 178:183]).any()

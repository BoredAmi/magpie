import math

import numpy as np

from jgb_rover_perception.self_filter_core import filter_self_hits

BOX = {'x': [-0.185, 0.150], 'y': [-0.170, 0.170]}
INC = math.pi / 2


def run(ranges, yaw=0.0):
    # beams at -180, -90, 0, +90 deg from a lidar at x = -0.13
    return filter_self_hits(ranges, -math.pi, INC, (-0.13, 0.0, yaw), BOX)


def test_front_hit_on_the_battery_is_removed_and_the_rest_kept():
    out = run([0.06, 0.5, 0.053, 0.5])
    assert np.isnan(out[2])
    np.testing.assert_allclose(out[[0, 1, 3]], [0.06, 0.5, 0.5], rtol=1e-6)


def test_yaw_moves_the_blocked_side():
    out = run([0.053, 0.5, 0.06, 0.5], yaw=math.pi)
    assert np.isnan(out[0]) and out[2] == np.float32(0.06)


def test_inf_and_nan_pass_through():
    out = run([math.inf, math.nan, math.inf, 1.0])
    assert np.isinf(out[0]) and np.isnan(out[1]) and np.isinf(out[2]) and out[3] == 1.0

import math

import numpy as np
import pytest

from jgb_rover_tasks.approach_core import ApproachConfig, ObjectTrack, drive_command, in_reach


@pytest.mark.parametrize('start', [(0.8, 0.0), (0.5, 0.25), (0.6, -0.3), (0.12, 0.0), (0.19, 0.05)])
def test_drives_to_the_stopping_point(start):
    cfg, obj, pose, turning = ApproachConfig(), np.array(start), np.zeros(3), False
    for _ in range(2000):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        rel = np.array([[c, s], [-s, c]]) @ (obj - pose[:2])
        v, w, turning, done = drive_command(rel, cfg, turning)
        assert abs(v) <= cfg.max_v and abs(w) <= cfg.max_w
        if done:
            break
        pose += 0.05 * np.array([v * c, v * s, w])
    assert done and in_reach(rel, cfg)


def test_track_averages_and_ignores_others():
    rng = np.random.default_rng(0)
    track = ObjectTrack([1.0, 0.0, 0.01], [0.12, 0.018, 0.018], 0.0, 'elongated', 1.0)
    for _ in range(60):
        yaw = rng.normal(0, 0.05) + rng.choice([0, math.pi])       # a pen looks the same turned by 180 degrees
        assert track.update(np.array([1.0, 0.0, 0.01]) + rng.normal(0, 0.004, 3), [0.12, 0.018, 0.018], yaw,
                            'elongated', 0.5)
    assert np.hypot(*(track.position - [1, 0, 0.01])[:2]) < 0.003
    assert abs(track.yaw) < 0.03
    assert not track.update([1.0, 0.3, 0.01], [0.03, 0.03, 0.03], 0.0, 'compact', 0.5)
    assert abs(track.position[1]) < 0.003


def test_a_recognised_pen_turns_like_a_long_object():
    """The learned detector sends classes instead of shapes. A pen's direction repeats after 180 deg, not after 90."""
    for label in ('elongated', 'marker_pen'):
        assert ObjectTrack([1.0, 0, 0.01], [0.12, 0.018, 0.018], 2.0, label, 1.0).yaw == pytest.approx(2.0 - math.pi)
    assert ObjectTrack([1.0, 0, 0.01], [0.03, 0.03, 0.03], 2.0, 'toy_block', 1.0).yaw == pytest.approx(2.0 - math.pi / 2)

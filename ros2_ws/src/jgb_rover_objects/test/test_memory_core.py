"""Object memory (no ROS needed)."""
import numpy as np
import pytest

from jgb_rover_objects.camera_core import Camera
from jgb_rover_objects.localise_core import Detection
from jgb_rover_objects.memory_core import ObjectMemory, should_be_visible
from jgb_rover_objects.render_core import render

CAM = Camera.looking_down(0.436, 0.1775)
FLOOR = render(CAM, [])[0]


def det(x, y, yaw=0.0, label='compact', score=0.9, std=0.005):
    return Detection(np.array([x, y, 0.015]), np.array([0.03, 0.03, 0.03]), yaw, label, score,
                     np.eye(3) * std ** 2, 0.1)


def watch(memory, frames, start=0.0):
    for i, dets in enumerate(frames):
        memory.update(dets, start + 0.2 * i, CAM, FLOOR)


def test_repeat_sightings_become_one_better_object():
    rng, m = np.random.default_rng(0), ObjectMemory()
    watch(m, [[det(0.8 + rng.normal(0, 0.01), rng.normal(0, 0.01), std=0.01)] for _ in range(40)])
    t, = m.confirmed()
    assert t.hits == 40 and np.hypot(t.x[0] - 0.8, t.x[1]) < 0.006
    assert m.cfg.min_std <= np.sqrt(t.P[0, 0]) < 0.006


def test_one_sighting_is_not_enough_and_is_dropped():
    m = ObjectMemory()
    watch(m, [[det(0.8, 0.0)], [], [], []])
    assert m.tracks == []
    m.update([det(0.8, 0.0)], 5.0)
    assert m.confirmed() == [] and len(m.tracks) == 1


def test_object_taken_away_is_forgotten_but_flicker_is_not():
    m = ObjectMemory()
    watch(m, [[det(0.8, 0.0)]] * 20 + [[]] + [[det(0.8, 0.0)]] * 3)
    assert len(m.confirmed()) == 1
    watch(m, [[]] * 6, start=10.0)
    assert m.tracks == []


def test_object_out_of_view_or_hidden_is_kept():
    m = ObjectMemory()
    watch(m, [[det(0.8, 0.0)]] * 10)
    turned = CAM.moved(np.diag([-1.0, -1.0, 1.0]), np.zeros(3))           # looks the other way
    hidden = np.minimum(FLOOR, 0.4)
    for i in range(50):
        m.update([], 3.0 + i, turned, FLOOR)
        m.update([], 3.5 + i, CAM, hidden)
    assert len(m.confirmed()) == 1


def test_two_close_objects_stay_two():
    m = ObjectMemory()
    watch(m, [[det(0.8, 0.0), det(0.8, 0.07, label='elongated')]] * 10)
    assert sorted(t.label for t in m.confirmed()) == ['compact', 'elongated']
    assert [t.hits for t in m.confirmed()] == [10, 10]


def test_duplicate_tracks_are_merged():
    m = ObjectMemory()
    watch(m, [[det(0.8, 0.0), det(0.8, 0.02)]] * 3)
    assert len(m.tracks) == 1


def test_yaw_average_across_the_wrap():
    """A block looks the same every 90 degrees, a pen every 180."""
    for size, period in ((0.03, np.pi / 2), (0.12, np.pi)):
        m, frames = ObjectMemory(), []
        for y in (0.05, period - 0.05, 0.04, period - 0.04):
            d = det(0.8, 0.0, yaw=y)
            d.size[0] = size
            frames.append([d])
        watch(m, frames)
        assert abs(m.tracks[0].yaw) < 0.01


@pytest.mark.parametrize('point,visible', [((0.8, 0.0, 0.015), True), ((3.0, 0.0, 0.015), False),
                                           ((-0.8, 0.0, 0.015), False), ((0.8, 2.0, 0.015), False)])
def test_should_be_visible(point, visible):
    assert should_be_visible(np.array(point), CAM, FLOOR, 1.8) is visible
    assert not should_be_visible(np.array(point), CAM, np.full_like(FLOOR, np.nan), 1.8)


def test_object_cut_by_the_border_is_not_expected():
    u, v = 25, 300
    point = CAM.t + CAM.dirs[v, u] * (-CAM.t[2] / CAM.dirs[v, u, 2])
    assert should_be_visible(point, CAM, FLOOR, 1.8)
    assert not should_be_visible(point, CAM, FLOOR, 1.8, radius=0.06)     # a pen there reaches out of the picture

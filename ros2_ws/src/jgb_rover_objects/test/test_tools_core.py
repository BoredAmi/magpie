"""Placement, labels and metrics (no ROS needed)."""
import numpy as np
import pytest

from jgb_rover_objects.coco_core import CocoWriter, polygons
from jgb_rover_objects.eval_core import match, summarise, yaw_error
from jgb_rover_objects.placement_core import FreeSpace, sample_objects, sample_viewpoint

WORLD = '''<sdf version="1.8"><world name="w">{}</world></sdf>'''
MODEL = '''<model name="{n}"><pose>{x} {y} 0.3 0 0 0</pose><link name="l"><collision name="c"><geometry>
<box><size>{sx} {sy} 0.6</size></box></geometry></collision></link></model>'''


@pytest.fixture
def space(tmp_path):
    """4 x 4 m room with a box in it."""
    parts = [('n', 0, 2, 4.1, .1), ('s', 0, -2, 4.1, .1), ('e', 2, 0, .1, 4.1), ('w', -2, 0, .1, 4.1),
             ('box', 1, 0, .4, .4)]
    f = tmp_path / 'w.sdf'
    f.write_text(WORLD.format(''.join(MODEL.format(n=n, x=x, y=y, sx=a, sy=b) for n, x, y, a, b in parts)))
    return FreeSpace(str(f))


def test_objects_are_free_apart_and_repeatable(space):
    a = sample_objects(space, np.random.default_rng(3), 15)
    assert a == sample_objects(space, np.random.default_rng(3), 15)
    xy = np.array(a)[:, :2]
    assert np.abs(xy).max() < 1.95 - 0.09                                # inside the walls
    assert np.all(np.maximum(np.abs(xy[:, 0] - 1), np.abs(xy[:, 1])) > 0.2)
    assert np.hypot(*xy.T).min() >= 0.35                                 # not under the robot
    gaps = np.hypot(*(xy[:, None] - xy[None]).transpose(2, 0, 1)) + 9 * np.eye(15)
    assert gaps.min() >= 0.25


def test_viewpoint_sees_the_target(space):
    rng, target = np.random.default_rng(0), (1.5, 0.0)
    for _ in range(20):
        x, y, yaw = sample_viewpoint(space, rng, target, [target])
        d = np.array(target) - (x, y)
        off = np.arctan2(d[1], d[0]) - yaw
        assert 0.45 <= np.hypot(*d) <= 1.6 and abs(np.arctan2(np.sin(off), np.cos(off))) <= 0.46
        assert space.line_of_sight((x, y), target)
    assert not space.line_of_sight((0.0, 0.0), target)
    assert sample_viewpoint(space, rng, target, [], distance=(5, 6)) is None


def test_polygon_covers_the_mask():
    mask = np.zeros((40, 60), bool)
    mask[10:13, 20:31] = True
    p, = polygons(mask)
    xy = np.array(p).reshape(-1, 2)
    assert xy.min(axis=0) == pytest.approx([20, 10], abs=0.13)
    assert xy.max(axis=0) == pytest.approx([31, 13], abs=0.13)
    mask[30, 5] = True
    assert len(polygons(mask)) == 2


def test_coco_entry():
    w = CocoWriter('test')
    mask = np.zeros((40, 60), bool)
    mask[10:13, 20:31] = True
    w.add_mask(w.add_image('a.png', 60, 40), 2, mask)
    a = w.data['annotations'][0]
    assert (a['bbox'], a['area'], a['image_id'], a['category_id']) == ([20, 10, 11, 3], 33, 1, 2)
    assert [c['id'] for c in w.data['categories']] == [1, 2, 3]


def test_yaw_error_period():
    assert yaw_error(np.pi - 0.1, 0.1, np.pi) == pytest.approx(0.2)
    assert yaw_error(0.1, np.pi / 2, np.pi / 2) == pytest.approx(0.1)
    assert np.isnan(yaw_error(1.0, 0.0, 0.0))


def test_matching_is_one_to_one_and_metrics_add_up():
    assert match([[0, 0], [0.02, 0]], [[0.01, 0], [5, 5]], 0.05) in ([(0, 0)], [(1, 0)])
    assert match([], [[0, 0]]) == []
    truths = [{'distance': 1.0, 'detected': True, 'error_m': 0.01, 'yaw_error_rad': float('nan')},
              {'distance': 1.0, 'detected': False}, {'distance': 2.0, 'detected': False}]
    s = summarise(truths, [1.2, 1.9], 0.0, 1.5)
    assert (s['recall'], s['precision'], s['false_positives']) == (0.5, 0.5, 1)
    assert s['position_error_mm']['median'] == 10.0 and s['yaw_error_deg'] is None
    assert summarise([], [], 0, 1)['recall'] is None

"""Baseline detector on ray-cast depth pictures with noise (no ROS needed)."""
import cv2
import numpy as np
import pytest

from jgb_rover_objects.camera_core import Camera, yaw_matrix
from jgb_rover_objects.eval_core import yaw_error
from jgb_rover_objects.localise_core import COMPACT, ELONGATED, detect, localise
from jgb_rover_objects.objects_core import CLASSES, ObjectPose
from jgb_rover_objects.render_core import render
from jgb_rover_objects.segment_core import DepthClusterSegmenter, Frame, InstanceMask, Segmenter

CAM = Camera.looking_down(0.436, 0.1775, 0.131)


def obj(cls, x, y, yaw=0.0):
    c = CLASSES[cls]
    return ObjectPose(c, 'red', np.array([x, y, c.size[2] / 2]), yaw_matrix(yaw))


def picture(objects=(), boxes=(), seed=0, true_camera=CAM):
    z, index = render(true_camera, objects, boxes=boxes)
    z = np.where((z > 0.2) & (z < 10), z + np.random.default_rng(seed).normal(0, 0.005, z.shape), np.nan)
    return Frame(z.astype(np.float32), CAM), index


def found(objects=(), boxes=(), **kw):
    return detect(DepthClusterSegmenter(), picture(objects, boxes, **kw)[0])


@pytest.mark.parametrize('cls', CLASSES)
@pytest.mark.parametrize('x,y,yaw', [(0.6, 0.1, 0.3), (1.0, -0.3, 1.2), (1.5, 0.2, 2.0)])
def test_finds_each_object_once(cls, x, y, yaw):
    o = obj(cls, x, y, yaw)
    dets = found([o])
    assert len(dets) == 1
    d = dets[0]
    assert np.hypot(*(d.position - o.position)[:2]) < 0.010
    assert d.size[2] == pytest.approx(o.cls.size[2], abs=0.005)
    assert d.label == (ELONGATED if cls == 'marker_pen' else COMPACT)
    if cls == 'marker_pen':
        assert yaw_error(d.yaw, yaw, np.pi) < np.radians(8)
        assert d.size[0] == pytest.approx(0.12, abs=0.02)


def test_empty_floor_gives_nothing():
    assert found() == []


def test_furniture_walls_and_large_things_are_rejected():
    boxes = [((2.0, 0, 0.3), (0.1, 6, 0.6)),            # wall
             ((0.9, 0.3, 0.225), (0.03, 0.03, 0.45)),    # chair leg
             ((1.0, -0.4, 0.03), (0.4, 0.3, 0.06)),      # low but wide
             ((0.9, 0.0, 0.40), (0.4, 0.4, 0.03))]       # seat above the floor
    assert found(boxes=boxes) == []


def test_wall_leaving_the_picture_sideways_is_rejected():
    """At the border only the foot of the wall can be visible, which is as low as an object."""
    for y in np.arange(0.5, 1.3, 0.1):
        assert found(boxes=[((1.0, y + 0.05, 0.3), (3.0, 0.1, 0.6))]) == []


def test_furniture_too_close_to_measure_is_rejected():
    """Of a box right in front of the lens only the foot is far enough away for the depth camera."""
    for x in (0.30, 0.36, 0.42):
        assert found(boxes=[((x + 0.15, 0.25, 0.2), (0.3, 0.2, 0.4))]) == []


def test_object_in_front_of_a_wall_and_under_a_table():
    o = obj('toy_block', 1.0, 0.0)
    dets = found([o], boxes=[((1.17, 0, 0.3), (0.1, 6, 0.6))])      # 10.5 cm between block and wall
    assert len(dets) == 1 and np.hypot(*(dets[0].position - o.position)[:2]) < 0.012
    assert len(found([o], boxes=[((1.0, 0, 0.72), (1.0, 1.0, 0.03))])) == 1


def test_neighbours_stay_separate():
    assert len(found([obj('ball', 0.8, 0.05), obj('toy_block', 0.8, -0.05), obj('ball', 0.95, 0.0)])) == 3


def test_floor_fit_corrects_a_small_mounting_error():
    o = obj('marker_pen', 1.2, 0.1, 0.7)
    tilted = Camera.looking_down(0.436 + np.radians(0.8), 0.1775, 0.131)
    frame, _ = picture([o], true_camera=tilted)
    dets = detect(DepthClusterSegmenter(), frame)
    assert len(dets) == 1 and dets[0].size[2] == pytest.approx(0.018, abs=0.006)
    raw = Frame(frame.depth, CAM, refit_floor=False)
    assert abs(np.nanmedian(raw.heights[250:300])) > 3 * abs(np.nanmedian(frame.heights[250:300]))


def test_stereo_like_noise_does_not_break_it():
    """Noise that is smooth over ~8 pixels and grows with the square of the range (4 mm at 1 m)."""
    objects = [obj('toy_block', 0.7, 0.2, 0.4), obj('marker_pen', 1.0, -0.2, 1.0), obj('ball', 1.3, 0.1)]
    for seed in range(3):
        z, _ = render(CAM, objects)
        g = cv2.GaussianBlur(np.random.default_rng(seed).normal(0, 1, z.shape), (0, 0), 4)
        z = np.where((z > 0.2) & (z < 10), z, np.nan)
        z = z + 0.004 * z ** 2 * g / g.std()
        dets = detect(DepthClusterSegmenter(), Frame(z.astype(np.float32), CAM))
        assert len(dets) == 3
        for o in objects:
            assert min(np.hypot(*(d.position - o.position)[:2]) for d in dets) < 0.02


def test_another_segmenter_can_replace_the_baseline():
    o = obj('ball', 0.9, 0.1)
    frame, index = picture([o])

    class Perfect(Segmenter):
        def segment(self, _):
            return [InstanceMask(index == 0, 'ball', 0.7)]
    d, = detect(Perfect(), frame)
    assert (d.label, d.score) == ('ball', 0.7) and np.hypot(*(d.position - o.position)[:2]) < 0.01


def test_mask_without_depth_gives_nothing():
    frame, _ = picture()
    frame.depth[:] = np.nan
    assert localise(frame, InstanceMask(np.ones(frame.depth.shape, bool))) is None
    assert DepthClusterSegmenter().segment(frame) == []

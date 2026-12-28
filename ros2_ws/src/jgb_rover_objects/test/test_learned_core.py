"""The learned segmenter around its network; the network itself is replaced by the true answer."""
import numpy as np
import pytest

from jgb_rover_objects.camera_core import Camera, yaw_matrix
from jgb_rover_objects.eval_core import yaw_error
from jgb_rover_objects.learned_core import LearnedConfig, LearnedSegmenter
from jgb_rover_objects.localise_core import detect
from jgb_rover_objects.objects_core import CLASSES, ObjectPose
from jgb_rover_objects.render_core import render
from jgb_rover_objects.segment_core import Frame

CAM = Camera.looking_down(0.436, 0.1775, 0.131)


class PerfectNet:
    """Logits at half resolution, like the real network."""

    def __init__(self, classes):
        self.classes = classes

    def setInput(self, blob):
        assert blob.shape == (1, 3, 480, 640) and blob.max() <= 1.0

    def forward(self):
        return np.stack([8.0 * (self.classes[::2, ::2] == k) for k in range(4)])[None].astype(np.float32)


def segmenter(classes):
    s = LearnedSegmenter.__new__(LearnedSegmenter)
    s.cfg, s.net = LearnedConfig(), PerfectNet(classes)
    return s


def scene(*items):
    objects = [ObjectPose(CLASSES[c], 'red', np.array([x, y, CLASSES[c].size[2] / 2]), yaw_matrix(yaw))
               for c, x, y, yaw in items]
    depth, index = render(CAM, objects)
    ids = np.array([0] + [o.cls.category_id for o in objects])
    depth = np.where((depth > 0.2) & (depth < 10), depth, np.nan).astype(np.float32)
    return objects, Frame(depth, CAM, np.zeros((480, 640, 3), np.uint8)), ids[index + 1]


def test_class_position_and_direction():
    objects, frame, classes = scene(('toy_block', 0.7, 0.2, 0.3), ('marker_pen', 0.9, -0.2, 1.0), ('ball', 1.3, 0.1, 0))
    found = detect(segmenter(classes), frame)
    assert sorted(d.label for d in found) == ['ball', 'marker_pen', 'toy_block']
    for o in objects:
        d = next(d for d in found if d.label == o.cls.name)
        assert np.hypot(*(d.position - o.position)[:2]) < 0.012
        if d.label == 'marker_pen':
            assert yaw_error(d.yaw, o.yaw, np.pi) < np.radians(8)


def test_pen_seen_from_its_end_stays_a_pen():
    """The visible part is short; only the class says that it is long."""
    _, frame, classes = scene(('marker_pen', 1.2, 0.0, 0.0))
    d, = detect(segmenter(classes), frame)
    assert d.label == 'marker_pen' and yaw_error(d.yaw, 0.0, np.pi) < np.radians(25)


def test_too_far_too_high_or_without_depth_is_dropped():
    _, frame, classes = scene(('ball', 2.6, 0.0, 0))
    assert detect(segmenter(classes), frame) == []
    _, frame, classes = scene(('ball', 1.0, 0.0, 0))
    assert len(detect(segmenter(classes), frame)) == 1
    frame = Frame(np.where(classes > 0, np.nan, frame.depth), CAM, frame.colour)
    assert detect(segmenter(classes), frame) == []
    wall = np.zeros((480, 640), int)
    wall[20:50, 300:340] = 3
    depth = np.minimum(np.nan_to_num(frame.depth, nan=9), 1.5).astype(np.float32)
    assert detect(segmenter(wall), Frame(depth, CAM, frame.colour)) == []


def test_flat_mark_on_the_floor_is_dropped():
    """The first network took dark gaps between floor boards for objects."""
    _, frame, classes = scene(('ball', 1.0, 0.0, 0))
    mark = classes.copy()
    mark[400:412, 100:130] = 1
    noisy = frame.depth + np.random.default_rng(0).normal(0, 0.005, frame.depth.shape).astype(np.float32)
    d, = detect(segmenter(mark), Frame(noisy, CAM, frame.colour))
    assert d.label == 'ball'


def test_needs_colour():
    _, frame, classes = scene(('ball', 1.0, 0.0, 0))
    with pytest.raises(ValueError):
        segmenter(classes).segment(Frame(frame.depth, CAM))

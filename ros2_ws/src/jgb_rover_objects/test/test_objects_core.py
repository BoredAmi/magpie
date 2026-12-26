"""Object models, camera and ray casting (no ROS needed)."""
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from jgb_rover_objects.camera_core import Camera, depth_to_metres, quat_to_matrix, yaw_matrix
from jgb_rover_objects.objects_core import CLASSES, COLOURS, ObjectPose, model_sdf, object_name, parse_name
from jgb_rover_objects.render_core import object_depth, render, visible_masks

MODELS = Path(__file__).resolve().parent.parent / 'models'


def on_floor(cls, x, y, yaw=0.0):
    c = CLASSES[cls]
    return ObjectPose(c, 'red', np.array([x, y, c.size[2] / 2]), yaw_matrix(yaw), object_name(1, cls, 'red'))


@pytest.mark.parametrize('cls', CLASSES)
def test_sdf_has_the_size_that_the_code_uses(cls):
    root = ET.fromstring(model_sdf(MODELS, cls, 'blue', 'obj_7_x_blue'))
    assert root.find('model').get('name') == 'obj_7_x_blue'
    assert root.find('.//diffuse').text == ' '.join(map(str, COLOURS['blue'])) + ' 1'
    size, geom = CLASSES[cls].size, root.find('.//visual/geometry')
    if CLASSES[cls].kind == 'box':
        assert tuple(map(float, geom.findtext('box/size').split())) == size
    elif CLASSES[cls].kind == 'sphere':
        assert 2 * float(geom.findtext('sphere/radius')) == pytest.approx(size[0])
    else:
        assert float(geom.findtext('cylinder/length')) == size[0]
        assert 2 * float(geom.findtext('cylinder/radius')) == pytest.approx(size[1])
    assert float(root.findtext('model/pose').split()[2]) == pytest.approx(size[2] / 2)


def test_names_carry_class_and_colour():
    assert parse_name(object_name(12, 'marker_pen', 'white')) == (CLASSES['marker_pen'], 'white')
    for other in ('arm_rover', 'wall_main_south', 'obj_1_sofa_red', 'link'):
        assert parse_name(other) is None


def test_camera_looks_down_and_projects_back():
    cam = Camera.looking_down(0.436, 0.1775, 0.131)
    assert np.allclose(cam.R @ cam.R.T, np.eye(3)) and np.linalg.det(cam.R) == pytest.approx(1)
    assert cam.R[2, 2] == pytest.approx(-np.sin(0.436))
    p = cam.t + cam.dirs[300, 100] * 0.7
    u, v, z = cam.project(p)
    assert (u[0], v[0], z[0]) == pytest.approx((100, 300, 0.7), abs=1e-3)
    turned = cam.moved(yaw_matrix(1.0), np.array([1.0, 2.0, 0.0]))
    assert np.allclose(turned.project(yaw_matrix(1.0) @ p + [1, 2, 0])[2], 0.7)
    assert np.allclose(quat_to_matrix(0, 0, np.sin(0.5), np.cos(0.5)), yaw_matrix(1.0))


def test_depth_units():
    mm = depth_to_metres(np.array([[0, 1500]], np.uint16))
    m = depth_to_metres(np.array([[-np.inf, 1.5]], np.float32))
    for d in (mm, m):
        assert np.isnan(d[0, 0]) and d[0, 1] == pytest.approx(1.5)


@pytest.mark.parametrize('cls,half', [('toy_block', 0.015), ('ball', 0.02), ('marker_pen', 0.06)])
def test_depth_of_the_nearest_point(cls, half):
    cam = Camera.looking_down(0.0, 0.0)                       # level, looks at the centre along +x
    obj = on_floor(cls, 1.0, 0.0)
    obj.position[2] = 0.0
    d = object_depth(cam, obj)
    assert d.min() == pytest.approx(1.0 - half, abs=1e-3)
    width = np.isfinite(d[240]).sum() / 337.36
    assert width == pytest.approx(CLASSES[cls].size[1], abs=0.005)


def test_occluded_pixels_are_not_visible():
    cam = Camera.looking_down(0.3, 0.1775)
    near, far = on_floor('ball', 0.5, 0.0), on_floor('toy_block', 0.6, 0.0)
    depth, index = render(cam, [near, far])
    (seen_near, full_near), (seen_far, full_far) = visible_masks(cam, [near, far], depth)
    assert seen_near.sum() == full_near.sum() == (index == 0).sum()
    assert 0 < seen_far.sum() < full_far.sum() and not (seen_near & seen_far).any()
    depth[:] = 0.3                                            # something right in front of the lens
    assert not any(s.any() for s, _ in visible_masks(cam, [near, far], depth))

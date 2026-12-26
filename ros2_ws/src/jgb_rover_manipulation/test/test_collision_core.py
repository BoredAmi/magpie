"""Unit tests for the clearance checks and the grasp check built on them (needs the built workspace)."""
import math

import numpy as np
import pytest

from jgb_rover_bringup.render_robot import expand_xacro
from jgb_rover_manipulation.arm_ik_core import ArmIK, surface_points
from jgb_rover_manipulation.collision_core import Shape, box, rover_shapes
from jgb_rover_manipulation.grasp_check import STATUS, GraspChecker


@pytest.fixture(scope='module')
def checker():
    ik = ArmIK(expand_xacro(['sim_gazebo:=false', 'camera_pitch:=0.436']))
    return GraspChecker(ik, rover_shapes(ik.root, wheel_size=(0.0435, 0.040)))


def test_box_distance():
    b = box('b', [2, 4, 6], [1, 0, 0], yaw=math.pi / 2)      # turned: 4 along x, 2 along y
    d = b.distance(np.array([[4.0, 0, 0], [1, 2, 0], [1, 0, 0], [6, 4, 0]]))
    np.testing.assert_allclose(d, [1, 1, -1, math.hypot(3, 3)], atol=1e-9)


def test_cylinder_and_sphere_distance():
    c = Shape('c', 'cylinder', np.array([1.0, 2.0]), np.eye(3), np.zeros(3))
    np.testing.assert_allclose(c.distance(np.array([[3.0, 0, 0], [0, 0, 5], [2, 0, 3]])), [2, 3, math.sqrt(2)])
    s = Shape('s', 'sphere', np.array([1.0]), np.eye(3), np.zeros(3))
    assert s.distance(np.array([[0, 3.0, 0]]))[0] == pytest.approx(2)


def test_surface_points_cover_a_triangle():
    tri = np.array([[[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0]]], float)
    p = surface_points(tri, 0.005)
    q = np.random.default_rng(0).dirichlet(np.ones(3), 200) @ tri[0]
    assert np.linalg.norm(q[:, None] - p[None], axis=2).min(axis=1).max() < 0.006


def test_tilted_camera_and_bracket_are_obstacles(checker):
    names = [s.name for s in checker.shapes]
    assert 'd435_and_bracket_collision' in names and 'd435_body_tilted_collision' in names
    assert not any(n.startswith('arm_') and n != 'arm_adapter_collision' for n in names)


def test_far_shapes_are_capped_and_near_ones_exact(checker):
    q = np.array([[0.0, 1.706, -0.635, 0.684, 0.0]])          # front_pick
    arm = checker.arm
    world = arm.world(q)
    d = arm.to_shapes(q, world, checker.shapes)[0]
    full = [min(s.distance(w).min() for w in world) for s in checker.shapes]
    np.testing.assert_allclose(d, np.minimum(full, 0.05), atol=1e-9)


def test_an_arm_pose_through_the_camera_is_rejected(checker):
    """Fingers pointing down where the camera is: the gripper would be inside it."""
    ik = checker.ik
    res = ik.solve([0.12, 0.0, 0.19], 0.0, 0.0, checker.cfg.gap)
    assert res.ok, res.reason
    q = np.array([[res.joints[n] for n in ik.names]])
    assert STATUS[checker.collision(q)[0][0]] == 'hits_rover'


def test_grasp_check_result_is_consistent(checker):
    x = np.arange(0.14, 0.30, 0.01)
    r = checker.check(np.column_stack([x, 0 * x]), 0.05, 0.0, 0.0)
    ok = r['status'] == 0
    assert ok.any() and not ok.all()
    assert not ok[-1]                                          # 0.29 m is out of reach
    assert np.all(r['kinematic'][ok]) and np.all(r['clearance'][ok] >= checker.cfg.rover_clearance)
    for q, xi, z in zip(r['q'][ok], x[ok], r['z'][ok]):
        point, tilt, _ = checker.ik.grasp_of(q, checker.cfg.gap)
        np.testing.assert_allclose(point, [xi, 0, z], atol=2e-5)
        assert abs(tilt) < 1e-4
        assert checker.arm.finger_bottoms(q[None]).min() >= checker.cfg.floor_clearance - 1e-4

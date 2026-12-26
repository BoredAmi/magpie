import math

import numpy as np
import pytest

from jgb_rover_bringup.drive_tools import load_spec
from jgb_rover_bringup.render_robot import expand_xacro
from jgb_rover_manipulation.arm_ik_core import ArmIK
from jgb_rover_manipulation.collision_core import rover_shapes
from jgb_rover_manipulation.grasp_check import STATUS, GraspChecker, GraspSettings
from jgb_rover_tasks.grasp_core import GraspPlanner, joint_path, plan_place
from jgb_rover_tasks.tray_core import DEPTH, HEIGHT, MARKER_Z, TrayTrack, inside, pose_from_marker


@pytest.fixture(scope='module')
def planner():
    spec = load_spec()
    ik = ArmIK(expand_xacro(['camera_pitch:=0.436']))
    poses = [[spec['arm_so101']['poses'][p][n[4:]] for n in ik.names] for p in ('stowed', 'carry')]
    return GraspPlanner(ik, rover_shapes(ik.root, wheel_size=(spec['drive']['wheel_radius'],
                                                              spec['drive']['wheel_width'])), *poses)


@pytest.mark.parametrize('size', [(0.03, 0.03, 0.03), (0.12, 0.019, 0.019), (0.04, 0.04, 0.04)])
@pytest.mark.parametrize('tray', [(0.185, 0.0, 0.0), (0.200, 0.015, 0.12), (0.170, -0.015, -0.12)])
def test_place_ends_over_the_tray(planner, size, tray):
    plan = plan_place(planner, tray, size)
    assert plan.ok, plan.reason
    point, _, _ = planner.ik.grasp_of(plan.path[-1], size[1])
    assert inside(point, *tray, margin=-0.04) and point[2] > HEIGHT + size[2] / 2
    assert plan.clearance > 0.008


def test_place_refuses_a_tray_out_of_reach(planner):
    assert not plan_place(planner, (0.40, 0.0, 0.0), (0.03, 0.03, 0.03)).ok


def test_folding_from_the_carrying_pose_is_free(planner):
    path = np.array(joint_path(planner.carry, planner.stowed))
    code, clear = GraspChecker(planner.ik, planner.shapes, GraspSettings()).collision(path)
    folded = np.abs(path - planner.stowed).max(axis=1) < 0.6         # there it rests against itself
    assert set(np.unique(code[~folded])) == {0}
    assert set(np.unique(code)) <= {0, STATUS.index('hits_itself')} and clear.min() > 0.015


def test_tray_pose_from_marker():
    yaw = 0.7
    n = np.array([-math.cos(yaw), -math.sin(yaw), 0.0])              # out of the front wall
    R = np.column_stack([np.cross([0, 0, 1.0], n), [0, 0, 1.0], n])
    assert np.allclose(pose_from_marker(R, np.array([1.0, 2.0, MARKER_Z])), [1.0, 2.0, yaw])
    assert pose_from_marker(R, np.array([1.0, 2.0, 0.4])) is None    # a wall marker
    track = TrayTrack()
    rng = np.random.default_rng(0)
    for _ in range(30):
        track.add(np.array([1.0, 2.0, yaw]) + rng.normal(0, [0.01, 0.01, 0.08]), 0.6)
    assert np.allclose(track.pose, [1.0, 2.0, yaw], atol=0.05)
    assert inside((1.0 + DEPTH / 2 * math.cos(yaw), 2.0 + DEPTH / 2 * math.sin(yaw)), *track.pose)

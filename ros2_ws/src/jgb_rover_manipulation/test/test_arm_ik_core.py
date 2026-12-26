"""Unit tests for the arm IK (needs the built workspace for the URDF and meshes, no running ROS)."""
import math

import numpy as np
import pytest

from jgb_rover_bringup.render_robot import expand_xacro, link_poses
from jgb_rover_manipulation.arm_ik_core import ArmIK

GAP = 0.05


@pytest.fixture(scope='module')
def ik():
    return ArmIK(expand_xacro(['sim_gazebo:=false']))


def q_of(ik, res):
    return np.array([res.joints[n] for n in ik.names])


def angle_diff(a, b, period):
    return abs((a - b + period / 2) % period - period / 2)


def test_batched_fk_agrees_with_the_urdf(ik):
    rng = np.random.default_rng(1)
    q = rng.uniform(ik.lower, ik.upper, (20, 5))
    frames = ik.fk(q)[-1]
    for qi, F in zip(q, frames):
        np.testing.assert_allclose(F, link_poses(ik.root, dict(zip(ik.names, qi)))[ik.frame], atol=1e-9)


def test_round_trip_over_the_floor_in_front(ik):
    rng = np.random.default_rng(2)
    solved = 0
    for _ in range(400):
        p = [rng.uniform(0.15, 0.32), rng.uniform(-0.15, 0.15), rng.uniform(0.01, 0.10)]
        tilt, yaw = rng.uniform(0, math.radians(60)), rng.uniform(0, math.pi)
        res = ik.solve(p, tilt, yaw, GAP)
        if not res.ok:
            assert res.reason and not res.joints
            continue
        solved += 1
        q = q_of(ik, res)
        assert np.all(q >= ik.lower) and np.all(q <= ik.upper)
        point, tilt2, yaw2 = ik.grasp_of(q, GAP)
        np.testing.assert_allclose(point, p, atol=2e-5)
        assert abs(tilt2 - tilt) < 1e-4
        assert angle_diff(yaw2, yaw, math.pi) < 1e-4
    assert solved > 100


def test_ik_recovers_joint_angles_it_was_given(ik):
    """FK first: every pose the arm can take with a downward gripper is found again by the IK."""
    rng = np.random.default_rng(3)
    checked = 0
    while checked < 100:
        q = rng.uniform(ik.lower, ik.upper)
        point, tilt, yaw = ik.grasp_of(q, GAP)
        pan = ik._pan_point
        radial = [math.cos(-q[0]), math.sin(-q[0])]
        if abs(tilt) > math.radians(70) or np.dot(point[:2] - pan[:2], radial) < 0.08:
            continue                                # reaching backwards over the shoulder is not covered
        res = ik.solve(point, tilt, yaw, GAP, seed=q)
        assert res.ok, (q, res.reason)
        np.testing.assert_allclose(q_of(ik, res), q, atol=1e-3)
        checked += 1


def test_limits_are_respected_with_a_margin(ik):
    margin = 0.1
    for x in np.arange(0.12, 0.40, 0.02):
        for tilt in np.radians([0, 20, 40, 60]):
            res = ik.solve([x, 0.0, 0.03], tilt, 0.3, GAP, limit_margin=margin)
            if res.ok:
                q = q_of(ik, res)
                assert np.all(q >= ik.lower + margin) and np.all(q <= ik.upper - margin)


@pytest.mark.parametrize('point, word', [([1.0, 0.0, 0.03], 'too far'), ([0.2, 0.9, 0.03], 'too far'),
                                         ([math.nan, 0.0, 0.03], 'finite')])
def test_unreachable_targets_fail_with_a_reason(ik, point, word):
    res = ik.solve(point, 0.0, 0.0, GAP)
    assert not res.ok and word in res.reason and not res.joints


def test_behind_the_robot_fails_on_the_pan_limit(ik):
    res = ik.solve([-0.25, 0.0, 0.10], math.radians(30), 0.0, GAP)
    assert not res.ok and 'shoulder_pan' in res.reason


def test_fingers_straddle_the_grasp_point(ik):
    """The real finger meshes, not the frame: equal distance to both sides, closing across the object."""
    p, yaw = np.array([0.22, 0.02, 0.05]), 0.7
    angle = ik.gripper.angle_for_gap(GAP)
    res = ik.solve(p, 0.0, yaw, GAP)
    assert res.ok, res.reason
    T = link_poses(ik.root, {**res.joints, 'arm_gripper': angle})[ik.frame]
    across = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    fixed = ik.gripper._fixed[ik.gripper._fixed[:, 2] > ik.gripper.fixed_tip_z - 0.01]
    side = [((pts @ T[:3, :3].T + T[:3, 3]) - p) @ across for pts in (fixed, ik.gripper.jaw_tip(angle))]
    side.sort(key=np.mean)
    assert side[0].max() == pytest.approx(-GAP / 2, abs=1e-3)
    assert side[1].min() == pytest.approx(GAP / 2, abs=1e-3)


def test_gripper_gap_matches_its_angle(ik):
    lo, hi = ik.gripper.gap_range
    assert 0 <= lo < 0.005 and hi > 0.06
    for gap in (0.01, 0.03, 0.06):
        assert ik.gripper.gap(ik.gripper.angle_for_gap(gap)) == pytest.approx(gap, abs=1e-3)
    with pytest.raises(ValueError):
        ik.gripper.angle_for_gap(0.5)

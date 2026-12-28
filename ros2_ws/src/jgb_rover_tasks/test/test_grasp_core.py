import math

import numpy as np
import pytest

from jgb_rover_bringup.drive_tools import load_spec
from jgb_rover_bringup.render_robot import expand_xacro
from jgb_rover_manipulation.arm_ik_core import ArmIK
from jgb_rover_manipulation.collision_core import rover_shapes
from jgb_rover_tasks.grasp_core import GraspPlanner, grasp_state

SIZES = {'block': ((0.03, 0.03, 0.03), 'compact'), 'pen': ((0.12, 0.018, 0.018), 'elongated'), 'known pen': ((0.12, 0.018, 0.018), 'marker_pen'),
         'ball': ((0.04, 0.04, 0.04), 'compact')}


@pytest.fixture(scope='module')
def planner():
    spec = load_spec()
    ik = ArmIK(expand_xacro(['camera_pitch:=0.436']))
    poses = [[spec['arm_so101']['poses'][p][n[4:]] for n in ik.names] for p in ('stowed', 'carry')]
    return GraspPlanner(ik, rover_shapes(ik.root, wheel_size=(spec['drive']['wheel_radius'],
                                                              spec['drive']['wheel_width'])), *poses)


@pytest.mark.parametrize('name', list(SIZES))
@pytest.mark.parametrize('yaw', [0.0, 0.7, 1.57, 2.5])
def test_plan_ends_at_the_object(planner, name, yaw):
    size, label = SIZES[name]
    plan = planner.plan(np.array([0.19, 0.0, size[2] / 2]), size, yaw, label)
    assert plan.ok, plan.reason
    point, tilt, long_axis = planner.ik.grasp_of(plan.descend[-1], size[1] + 0.024)
    assert np.allclose(point[:2], [0.19, 0.0], atol=1e-4) and abs(tilt - plan.tilt) < 1e-4
    if label in ('elongated', 'marker_pen'):
        assert abs(math.sin(long_axis - yaw)) < 1e-3
    assert np.allclose(plan.reach[-1], plan.descend[0])
    steps = np.diff(np.array(plan.reach + plan.descend[1:]), axis=0)
    assert np.abs(steps).max() < 0.2


def test_carried_object_touches_nothing(planner):
    """The longest object (a pen, 12 cm) on the way from the pick to the carrying pose."""
    size, label = SIZES['pen']
    plan = planner.plan(np.array([0.19, 0.0, 0.009]), size, 0.0, label)
    pen = np.stack(np.meshgrid([-0.018, 0.0], np.linspace(-0.06, 0.06, 13), [-0.009, 0.009], indexing='ij'), -1)
    F = planner.ik.fk(np.array(plan.carry))[-1]
    points = np.einsum('nij,pj->npi', F[:, :3, :3], pen.reshape(-1, 3)) + F[:, None, :3, 3]
    assert points[:, :, 2].min() > 0.03
    assert min(s.distance(points).min() for s in planner.shapes) > 0.008      # the grasp itself is planned with 5 mm
    assert points[-1, :, 0].max() < load_spec()['footprint']['front_x']


def test_pen_in_the_gap_between_two_postures(planner):
    plan = planner.plan(np.array([0.1919, 0.0, 0.0095]), (0.1195, 0.0191, 0.0191), math.radians(67.9), 'elongated')
    assert plan.ok, plan.reason


def test_refuses_what_does_not_fit(planner):
    assert 'wide' in planner.plan(np.array([0.19, 0, 0.05]), (0.09, 0.09, 0.05), 0.0, 'compact').reason
    assert not planner.plan(np.array([0.45, 0, 0.015]), (0.03, 0.03, 0.03), 0.0, 'compact').ok


def test_grasp_state():
    assert [grasp_state(g, 0.03) for g in (0.002, 0.029, 0.054)] == ['empty', 'held', 'open']
    # the width was underestimated, but the fingers stopped on the object
    assert [grasp_state(g, 0.021, 0.045) for g in (0.002, 0.0393, 0.0449)] == ['empty', 'held', 'open']

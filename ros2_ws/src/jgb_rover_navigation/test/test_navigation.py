import os

import numpy as np
import yaml

from jgb_rover_navigation.cmd_vel_gate import is_stowed
from jgb_rover_navigation.footprint import as_nav2_string, footprint_polygon
from jgb_rover_navigation.nav_goals_test import polygon_gap

SPEC = yaml.safe_load(open(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..', 'robot_spec.yaml')))


def test_footprint_covers_the_robot_and_is_convex():
    p = np.array(footprint_polygon(SPEC))
    fp = SPEC['footprint']
    assert p[:, 0].max() == fp['front_x'] and p[:, 0].min() == fp['rear_x']
    assert np.ptp(p[:, 1]) == fp['overall_width_incl_wheels']
    e = np.roll(p, -1, axis=0) - p
    cross = e[:, 0] * np.roll(e[:, 1], -1) - e[:, 1] * np.roll(e[:, 0], -1)
    assert np.all(cross > 0) or np.all(cross < 0)
    assert len(yaml.safe_load(as_nav2_string(p))) == len(p)


def test_gate_blocks_unless_every_arm_joint_is_stowed():
    stowed = {'arm_a': 0.0, 'arm_b': 1.0}
    assert is_stowed({'arm_a': 0.05, 'arm_b': 0.95, 'wheel': 9.0}, stowed, 0.1)
    assert not is_stowed({'arm_a': 0.05, 'arm_b': 0.5}, stowed, 0.1)
    assert not is_stowed({'arm_a': 0.0}, stowed, 0.1)          # joint missing


def test_polygon_gap_sign():
    square = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float)
    assert np.isclose(polygon_gap(square, np.array([[2.0, 0.0]])), 1.0)
    assert polygon_gap(square, np.array([[0.5, 0.0]])) < 0

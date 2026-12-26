"""Two safety checks for Nav2 in the simulation (bringup + navigation running, robot in the main room):

  low box:  an 8 cm high box, below the lidar beam (0.156 m), is put across the direct path. The robot must reach
            the goal without touching it, so the camera scan has to do the work.
  arm out:  with the arm at front_pick, a goal must not move the robot.

  ros2 run jgb_rover_navigation nav_safety_test --out results/navigation/safety.json
"""
import argparse
import json
import math
import os
import subprocess

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from jgb_rover_bringup.drive_tools import DriveHarness, load_spec
from jgb_rover_bringup.world_geometry import Box, load_world
from jgb_rover_navigation.footprint import footprint_polygon
from jgb_rover_navigation.nav_goals_test import polygon_gap, surface_points
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.utilities import remove_ros_args
from trajectory_msgs.msg import JointTrajectoryPoint

START, GOAL, LOW_BOX = (-0.6, -1.4, 0.0), (0.9, -0.3, 0.6), (0.15, -0.85, 0.63, 0.20, 0.30, 0.08)


def spawn_box(name, x, y, yaw, sx, sy, sz):
    size = f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
    sdf = (f'<sdf version="1.8"><model name="{name}"><static>true</static><link name="l">'
           f'<collision name="c">{size}</collision><visual name="v">{size}<material><diffuse>0.7 0.3 0.1 1</diffuse>'
           f'<ambient>0.7 0.3 0.1 1</ambient></material></visual></link></model></sdf>')
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-name', name, '-string', sdf, '-x', str(x), '-y', str(y),
                    '-z', str(sz / 2), '-Y', str(yaw)], check=True, capture_output=True, timeout=30)


class Tester:
    def __init__(self):
        self.h = DriveHarness({'gt': '/ground_truth/odom'}, name='nav_safety_test')
        self.nav = ActionClient(self.h, NavigateToPose, '/navigate_to_pose')
        self.arm = ActionClient(self.h, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.h.wait_ready()
        if not (self.nav.wait_for_server(timeout_sec=30.0) and self.arm.wait_for_server(timeout_sec=30.0)):
            raise SystemExit('Nav2 or the arm controller is not running')
        self.poses = load_spec()['arm_so101']['poses']

    def send(self, client, goal, timeout):
        """Returns (finished, status) after at most timeout s of sim time; cancels when late."""
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.h, fut)
        res, t0 = fut.result().get_result_async(), self.h.now_s()
        while not res.done() and self.h.now_s() - t0 < timeout:
            rclpy.spin_once(self.h, timeout_sec=0.1)
        if not res.done():
            rclpy.spin_until_future_complete(self.h, fut.result().cancel_goal_async(), timeout_sec=5.0)
            return False, None
        return True, res.result().status

    def goto(self, x, y, yaw, timeout=90.0):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        i0 = len(self.h.tracks['gt'].t)
        done, status = self.send(self.nav, g, timeout)
        self.h.get_logger().info(f'goal ({x}, {y}): status {status}')
        return done and status == 4, tuple(a[i0:] for a in self.h.tracks['gt'].arrays())

    def move_arm(self, name, seconds=3.0):
        g = FollowJointTrajectory.Goal()
        joints = [j for j in self.poses[name] if j != 'gripper']
        g.trajectory.joint_names = ['arm_' + j for j in joints]
        g.trajectory.points = [JointTrajectoryPoint(positions=[float(self.poses[name][j]) for j in joints],
                                                    time_from_start=Duration(sec=int(seconds)))]
        return self.send(self.arm, g, seconds + 5.0) == (True, 4)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='nav_safety.json')
    args = ap.parse_args(remove_ros_args()[1:])
    rclpy.init()
    t = Tester()
    poly = np.array(footprint_polygon(load_spec()))
    if np.sum(poly[:, 0] * np.roll(poly[:, 1], -1) - np.roll(poly[:, 0], -1) * poly[:, 1]) < 0:
        poly = poly[::-1]
    boxes, circles = load_world(os.path.join(get_package_share_directory('jgb_rover_gazebo'), 'worlds', 'apartment.sdf'))
    out = {}

    at_start, _ = t.goto(*START)
    spawn_box('low_box', *LOW_BOX)
    pts = surface_points([Box('low_box', *LOW_BOX[:5])], [])
    walls = surface_points(boxes, circles)
    reached, (_, x, y, yaw) = t.goto(*GOAL)

    def gap(points):
        best = math.inf
        for k in range(len(x)):
            c, s = math.cos(yaw[k]), math.sin(yaw[k])
            rel = points - [x[k], y[k]]
            near = rel[np.hypot(*rel.T) < 0.8]
            if len(near):
                best = min(best, polygon_gap(poly, near @ np.array([[c, -s], [s, c]])))
        return best
    d = np.array(GOAL[:2]) - START[:2]
    rel = np.array(LOW_BOX[:2]) - START[:2]
    out['low_box'] = {'at_start': at_start, 'goal_reached': reached, 'gap_to_box_m': gap(pts), 'gap_to_walls_m': gap(walls),
                      'box_height_m': LOW_BOX[5], 'box_offset_from_direct_line_m': float(abs(d[0] * rel[1] - d[1] * rel[0]) / np.hypot(*d))}
    out['low_box']['passed'] = bool(at_start and reached and out['low_box']['gap_to_box_m'] > 0)

    arm_out = t.move_arm('front_pick')
    _, (_, x, y, yaw) = t.goto(-0.6, 0.3, 0.0, timeout=12.0)
    moved = float(np.hypot(x - x[0], y - y[0]).max())
    turned = float(np.degrees(np.abs(yaw - yaw[0]).max()))
    back = t.move_arm('stowed')
    drives_again, _ = t.goto(0.3, 0.3, 0.0)
    out['arm_out'] = {'arm_reached_front_pick': arm_out, 'moved_m': moved, 'turned_deg': turned,
                      'arm_stowed_again': back, 'drives_again': drives_again,
                      'passed': bool(arm_out and moved < 0.01 and turned < 1.0 and back and drives_again)}

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out, indent=1))
    ok = all(v['passed'] for v in out.values())
    print('PASS' if ok else 'FAIL')
    t.h.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""SO-101 pose test in simulation: stowed -> front_pick -> stowed through arm_controller.

For each move: time until the action finishes, final joint error (from /joint_states) vs the
robot_spec arm_so101.poses target. Saves the D435 colour image and a rendered PNG of every pose
to --out (default results/arm). Also opens and closes the gripper once.

  ros2 launch jgb_rover_bringup bringup_sim.launch.py headless:=true headless_rendering:=true rviz:=false
  ros2 run jgb_rover_bringup arm_pose_test.py
"""
import argparse
import math
import os
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from jgb_rover_bringup.drive_tools import load_spec
from jgb_rover_bringup import render_robot

PREFIX = 'arm_'


class ArmPoseTest(Node):
    def __init__(self):
        super().__init__('arm_pose_test', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.joints = {}
        self.image = None
        self.create_subscription(JointState, '/joint_states', self.js_cb, 10)
        self.create_subscription(Image, '/camera/color/image_raw', self.img_cb, 2)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')

    def js_cb(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def img_cb(self, msg):
        self.image = msg

    def wait(self, future, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result() if future.done() else None

    def settle(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def move(self, target, arm_joints, duration):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [PREFIX + j for j in arm_joints]
        pt = JointTrajectoryPoint()
        pt.positions = [float(target[j]) for j in arm_joints]
        pt.time_from_start = Duration(sec=int(duration), nanosec=int((duration % 1) * 1e9))
        goal.trajectory.points = [pt]
        self.settle(0.3)            # refresh the sim clock (it goes stale while a PNG is rendered)
        t0 = self.get_clock().now()
        handle = self.wait(self.arm.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            return None, 'goal rejected'
        res = self.wait(handle.get_result_async(), duration + 15.0)
        dt = (self.get_clock().now() - t0).nanoseconds * 1e-9
        code = res.result.error_code if res else 'timeout'
        return dt, code


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=3.0, help='s per move')
    ap.add_argument('--out', default='results/arm')
    ap.add_argument('--no-render', action='store_true')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    spec = load_spec()
    arm = spec['arm_so101']
    arm_joints = [j for j in arm['joints'] if j != 'gripper']
    rclpy.init()
    node = ArmPoseTest()
    if not node.arm.wait_for_server(timeout_sec=20.0):
        print('arm_controller action server not found: is the simulation running with arm:=true?')
        return 1
    node.settle(1.0)
    urdf = None if args.no_render else render_robot.expand_xacro(['sim_gazebo:=false'])

    ok = True
    rows = []
    for i, name in enumerate(['stowed', 'front_pick', 'stowed']):
        target = arm['poses'][name]
        dt, code = node.move(target, arm_joints, args.duration)
        node.settle(0.5)
        errs = {j: node.joints.get(PREFIX + j, math.nan) - target[j] for j in arm_joints}
        worst = max(abs(e) for e in errs.values())
        good = code == 0 and worst < math.radians(2.0)
        ok &= good
        rows.append((name, dt, code, worst))
        print(f'{i}: -> {name:10s} time {dt if dt else float("nan"):5.2f} s (commanded {args.duration:.1f} s) '
              f'result {code}, max joint error {math.degrees(worst):.2f} deg '
              f'[' + ', '.join(f'{j} {math.degrees(e):+.2f}' for j, e in errs.items()) + ']'
              + ('' if good else '  <-- FAIL'))
        if node.image is not None:
            try:
                import cv2
                from cv_bridge import CvBridge
                img = CvBridge().imgmsg_to_cv2(node.image, 'bgr8')
                cv2.imwrite(os.path.join(args.out, f'{i}_{name}_camera.png'), img)
            except Exception as e:   # noqa: BLE001
                print('  camera image not saved:', e)
        if urdf:
            actual = {PREFIX + j: node.joints.get(PREFIX + j, 0.0) for j in arm['joints']}
            render_robot.render(urdf, actual, os.path.join(args.out, f'{i}_{name}_render.png'),
                                f'{spec["robot_name"]}: {name} (simulated joint angles)')

    # gripper: open, then back to the spec value
    if node.gripper.wait_for_server(timeout_sec=5.0):
        for pos in (1.0, float(arm['poses']['stowed']['gripper'])):
            g = GripperCommand.Goal()
            g.command.position = pos
            g.command.max_effort = 10.0
            h = node.wait(node.gripper.send_goal_async(g), 5.0)
            r = node.wait(h.get_result_async(), 10.0) if h and h.accepted else None
            node.settle(0.3)
            print(f'gripper -> {pos:.2f} rad: reached {node.joints.get(PREFIX + "gripper", math.nan):.3f} rad '
                  f'({"ok" if r else "no result"})')
    else:
        print('gripper_controller not found')
    print('RESULT:', 'PASS' if ok else 'FAIL', f'(images in {args.out})')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())

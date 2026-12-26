#!/usr/bin/env python3
"""Phase 4 check (docs/hw_v2_plan.md): plan + execute stowed <-> front_pick --cycles times through MoveIt (move_group).

Per move: success, planning time (wall time of a separate plan-only request, round trip included), execution time, and the minimum clearance between the arm and the
D435 + bracket box (the plain box, not MoveIt's padded one), along the planned trajectory. Clearance
is the distance from the arm's collision-mesh vertices (forward kinematics from the URDF, trajectory
densified to --densify steps between points) to the box; vertices only, so a few tenths of a mm optimistic.
Writes a JSON summary to --out.

Needs bringup_sim.launch.py and move_group.launch.py running.

  ros2 run jgb_rover_moveit_config moveit_cycle_test.py --cycles 10 --out results/hw_v2/moveit_cycle.json
"""
import argparse
import json
import os
import statistics
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from jgb_rover_bringup.render_robot import expand_xacro, link_poses, origin_tf, stl_triangles
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node

ERR = {v: k for k, v in MoveItErrorCodes.__dict__.items() if k.isupper() and isinstance(v, int)}


class ArmGeometry:
    """Arm collision-mesh vertices per link and the plain D435 + bracket boxes (camera_link frame)."""

    def __init__(self, camera_pitch=''):
        self.root = ET.fromstring(expand_xacro(['arm:=true', f'camera_pitch:={camera_pitch}']))
        self.verts = {}
        for link in self.root.findall('link'):
            name = link.get('name')
            if not name.startswith('arm_'):
                continue
            pts = []
            for c in link.findall('collision'):
                m = c.find('geometry/mesh')
                if m is None:
                    continue
                v = np.unique(stl_triangles(m.get('filename').replace('file://', '')).reshape(-1, 3).round(5), axis=0)
                T = origin_tf(c)
                pts.append(v @ T[:3, :3].T + T[:3, 3])
            if pts:
                self.verts[name] = np.vstack(pts)
        cam = self.root.find("link[@name='camera_link']")
        # bracket box, plus the tilted camera body when camera_pitch is not 0
        self.boxes = [(origin_tf(col), np.array([float(s) for s in col.find('geometry/box').get('size').split()]) / 2)
                      for col in cam.findall('collision')]

    def clearance(self, joints):
        poses = link_poses(self.root, joints)
        best, where = np.inf, ''
        for box_T, half in self.boxes:
            inv = np.linalg.inv(poses['camera_link'] @ box_T)
            for name, v in self.verts.items():
                T = inv @ poses[name]
                p = v @ T[:3, :3].T + T[:3, 3]
                d = np.linalg.norm(np.maximum(np.abs(p) - half, 0.0), axis=1)
                i = int(np.argmin(d))
                if d[i] < best:
                    best, where = float(d[i]), name
        return best, where


class Cycle(Node):
    def __init__(self, spec):
        super().__init__('moveit_cycle_test')
        self.spec = spec
        self.client = ActionClient(self, MoveGroup, '/move_action')

    def move(self, pose_name, planning_time, plan_only=False):
        pose = self.spec['arm_so101']['poses'][pose_name]
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = 'arm'
        r.num_planning_attempts = 1
        r.allowed_planning_time = planning_time
        plan = self.spec['arm_so101']['planning']
        r.max_velocity_scaling_factor = float(plan['max_velocity_scaling'])
        r.max_acceleration_scaling_factor = 1.0
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name='arm_' + j, position=float(v), tolerance_above=1e-3, tolerance_below=1e-3,
                            weight=1.0)
            for j, v in pose.items() if j != 'gripper'])]
        goal.planning_options.plan_only = plan_only
        goal.planning_options.replan = False
        t0 = time.monotonic()
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        res_fut = fut.result().get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        res = res_fut.result().result
        return res, time.monotonic() - t0


def densify(traj, steps):
    names = list(traj.joint_names)
    pts = [np.array(p.positions) for p in traj.points]
    out = []
    for a, b in zip(pts[:-1], pts[1:]):
        for s in np.linspace(0, 1, steps, endpoint=False):
            out.append(dict(zip(names, a + s * (b - a))))
    if pts:
        out.append(dict(zip(names, pts[-1])))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cycles', type=int, default=10, help='stowed -> front_pick -> stowed round trips')
    ap.add_argument('--planning-time', type=float, default=5.0)
    ap.add_argument('--densify', type=int, default=10)
    ap.add_argument('--out', default='moveit_cycle.json')
    ap.add_argument('--camera-pitch', default='', help='rad, same as the launch files; empty = robot_spec.yaml')
    args = ap.parse_args()

    spec = yaml.safe_load(open(os.path.join(get_package_share_directory('jgb_rover_description'), 'config',
                                            'robot_spec.yaml')))
    geo = ArmGeometry(args.camera_pitch)
    for name in ('stowed', 'front_pick'):
        joints = {'arm_' + k: v for k, v in spec['arm_so101']['poses'][name].items()}
        c, link = geo.clearance(joints)
        print(f'static clearance at {name:10s}: {c * 1000:6.1f} mm ({link})')

    rclpy.init()
    node = Cycle(spec)
    if not node.client.wait_for_server(timeout_sec=30.0):
        raise SystemExit('no /move_action: start move_group.launch.py')
    # start from stowed, then cycles x (front_pick, stowed)
    res, _ = node.move('stowed', args.planning_time)
    print(f'to stowed first: {ERR.get(res.error_code.val, res.error_code.val)}')
    rows = []
    for i in range(args.cycles):
        for target in ('front_pick', 'stowed'):
            # the MoveGroup result's planning_time stays 0 on Humble: time a plan-only request instead
            plan_res, plan_wall = node.move(target, args.planning_time, plan_only=True)
            res, wall = node.move(target, args.planning_time)
            res.planning_time = plan_wall if plan_res.error_code.val == MoveItErrorCodes.SUCCESS else float('nan')
            ok = res.error_code.val == MoveItErrorCodes.SUCCESS
            traj = res.planned_trajectory.joint_trajectory
            clear, link = np.inf, ''
            for js in densify(traj, args.densify):
                c, l = geo.clearance(js)
                if c < clear:
                    clear, link = c, l
            dur = traj.points[-1].time_from_start.sec + traj.points[-1].time_from_start.nanosec * 1e-9 \
                if traj.points else 0.0
            row = {'cycle': i + 1, 'target': target, 'success': ok, 'error': ERR.get(res.error_code.val),
                   'planning_time_s': res.planning_time, 'trajectory_s': dur, 'wall_s': wall,
                   'points': len(traj.points), 'min_clearance_mm': clear * 1000 if np.isfinite(clear) else None,
                   'closest_link': link}
            rows.append(row)
            print(f'{i + 1:2d} -> {target:10s} {"OK  " if ok else "FAIL"} {row["error"]:>12s}  plan '
                  f'{res.planning_time:5.3f} s  traj {dur:4.2f} s  {len(traj.points):3d} pts  clearance '
                  f'{clear * 1000:6.1f} mm ({link})')
    node.destroy_node()
    rclpy.shutdown()

    okr = [r for r in rows if r['success']]
    summary = {
        'moves': len(rows), 'succeeded': len(okr), 'success_rate': len(okr) / max(1, len(rows)),
        'planning_time_s': {'mean': statistics.mean(r['planning_time_s'] for r in okr) if okr else None,
                            'max': max((r['planning_time_s'] for r in okr), default=None)},
        'min_clearance_mm': min((r['min_clearance_mm'] for r in okr if r['min_clearance_mm'] is not None),
                                default=None),
        'padding_mm': spec['arm_so101']['planning']['camera_box_padding'] * 1000,
        'rows': rows}
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    json.dump(summary, open(args.out, 'w'), indent=2)
    print(f"\n{summary['succeeded']}/{summary['moves']} moves OK, planning time mean "
          f"{summary['planning_time_s']['mean']:.3f} s max {summary['planning_time_s']['max']:.3f} s, "
          f"min clearance to the D435 + bracket {summary['min_clearance_mm']:.1f} mm "
          f"(padding {summary['padding_mm']:.0f} mm) -> {args.out}")
    print('PASS' if summary['success_rate'] == 1.0 else 'FAIL')


if __name__ == '__main__':
    main()

"""Simulation test of pick_object: random object, place and direction; success is judged by the simulator's true pose.

  ros2 launch jgb_rover_bringup bringup_sim.launch.py headless:=true headless_rendering:=true rviz:=false \
      camera_pitch:=0.436 slam:=false
  ros2 launch jgb_rover_objects objects.launch.py memory:=false
  ros2 run jgb_rover_tasks pick_test --trials 30 --seed 1 --out results/pick/pick_seed1.json

Success = in the carrying pose and after 2 s of waiting, the object has left the floor and is between the fingers. The
picker itself never sees the true pose; its own opinion (from the gripper opening) is compared with the truth.
"""
import argparse
import json
import math
import os
from collections import Counter

import numpy as np
import rclpy
from jgb_rover_objects.objects_core import CLASSES, COLOURS
from jgb_rover_objects.sim_tools import ROBOT, Gazebo
from rclpy.utilities import remove_ros_args

from jgb_rover_tasks.approach_core import wrap
from jgb_rover_tasks.pick_object import PickFailed, Picker


def wilson(k, n, z=1.96):
    """95 % confidence interval of a success rate."""
    if n == 0:
        return [0.0, 1.0]
    p, d = k / n, 1 + z * z / n
    mid, half = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(mid - half, 3), round(mid + half, 3)]


def in_robot(poses, name):
    (R, t), (Ro, to) = poses[ROBOT], poses[name]
    return R.T @ (to - t), R.T @ Ro


def drive_back(node, target, timeout=40.0):
    """Reverse to within a few cm of where the trial began (odom frame)."""
    def done():
        R, t = node.base_in_odom()
        rel = R.T @ (target - t)
        if rel[0] > -0.02:
            return True
        node.send(-0.15, 0.0)
        return False
    node.spin_until(done, timeout)
    node.send()
    node.sleep(0.5)


def turn_to(node, yaw, timeout=20.0):
    def done():
        R, _ = node.base_in_odom()
        e = wrap(yaw - math.atan2(R[1, 0], R[0, 0]))
        if abs(e) < 0.03:
            return True
        node.send(0.0, math.copysign(min(max(1.5 * abs(e), 0.15), 0.6), e))
        return False
    node.spin_until(done, timeout)
    node.send()
    node.sleep(0.5)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--trials', type=int, default=30)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--objects', nargs='+', choices=list(CLASSES), default=list(CLASSES))
    ap.add_argument('--camera-pitch', type=float, default=0.436)
    ap.add_argument('--out', default='pick.json')
    args = ap.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node, sim, rng = Picker(camera_pitch=args.camera_pitch), Gazebo('apartment'), np.random.default_rng(args.seed)
    node.wait_ready()
    sim.clear()
    names, trials = args.objects, []
    home_R, home = node.base_in_odom()
    home_yaw = math.atan2(home_R[1, 0], home_R[0, 0])
    for i in range(args.trials):
        cls, colour = names[i % len(names)], list(COLOURS)[rng.integers(len(COLOURS))]
        distance, bearing, yaw = rng.uniform(0.45, 0.80), rng.uniform(-0.45, 0.45), rng.uniform(-math.pi, math.pi)
        R, t = sim.poses()[ROBOT]
        heading = math.atan2(R[1, 0], R[0, 0])
        x, y = t[:2] + distance * np.array([math.cos(heading + bearing), math.sin(heading + bearing)])
        obj = sim.spawn([(cls, colour, float(x), float(y), yaw)])[0]
        node.sleep(1.0)
        rec = {'trial': i, 'object': cls, 'colour': colour, 'distance_m': round(distance, 3),
               'bearing_deg': round(math.degrees(bearing), 1), 'yaw_deg': round(math.degrees(yaw), 1)}
        # the true object position when the robot has stopped, to separate approach errors from grasp errors
        truth, plan = {}, node.grasp

        def grasp(log):
            p, R_obj = in_robot(sim.poses(), obj)
            believed, _ = node.object_in_base()
            truth['object_at_m'] = [round(float(v), 4) for v in p[:2]]
            truth['belief_error_mm'] = round(1e3 * float(np.hypot(*(believed - p)[:2])), 1)
            plan(log)
        node.grasp = grasp
        rec['picker'] = node.pick()
        node.grasp = plan
        node.sleep(2.0)
        poses = sim.poses()
        if obj in poses:
            p, _ = in_robot(poses, obj)
            fingers = node.ik.fk([node.joints[n] for n in node.ik.names])[-1][0]
            held = fingers[:3, :3].T @ (p - fingers[:3, 3])
            truth['object_height_m'] = round(float(p[2]), 3)
            truth['from_fingertips_m'] = [round(float(v), 3) for v in held]
            rec['success'] = bool(p[2] > 0.06 and np.linalg.norm(held) < 0.08)
        else:
            rec['success'] = False
        rec['truth'] = truth
        rec['picker_was_right'] = rec['picker']['ok'] == rec['success']
        trials.append(rec)
        print(json.dumps(rec), flush=True)
        # tidy up for the next trial
        sim.clear()
        try:
            off = np.abs(np.array([node.joints[n] for n in node.ik.names]) - node.stowed).max()
            if off > 0.05:
                now = np.array([node.joints[n] for n in node.ik.names])
                node.move_arm([now, np.array(node.carry), np.array(node.stowed)], 'tidy', 8.0)
            node.move_gripper(node.ik.gripper.angle_for_gap(0.01))
        except PickFailed as e:
            print(f'cannot continue: {e}')
            break
        drive_back(node, home)
        turn_to(node, home_yaw)

        n, k = len(trials), sum(r['success'] for r in trials)
        errors = [r['truth']['belief_error_mm'] for r in trials if 'belief_error_mm' in r['truth']]
        out = {'settings': vars(args), 'trials': n, 'successes': k, 'success_rate': round(k / n, 3),
               'confidence_95': wilson(k, n),
               'per_object': {c: [sum(r['success'] for r in trials if r['object'] == c),
                                  sum(r['object'] == c for r in trials)] for c in names},
               'failures': dict(Counter(r['picker'].get('failed_at', 'not noticed') for r in trials if not r['success'])),
               'picker_was_right': sum(r['picker_was_right'] for r in trials),
               'belief_error_at_grasp_mm': {'median': float(np.median(errors)), 'max': max(errors)} if errors else None,
               'details': trials}
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, 'w') as f:
            json.dump(out, f, indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != 'details'}, indent=1))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""Send Nav2 goals in the simulation and judge them with the ground truth.

Goals are random free poses in the apartment (seeded, at least --clearance from every obstacle); goal and map
frame agree because the robot spawns at the world origin. Per goal: Nav2 result, true position / heading error,
time, and the smallest gap between the robot's outline and any wall or furniture leg on the way (0 = contact).

  ros2 launch jgb_rover_bringup bringup_sim.launch.py camera_pitch:=0.436
  ros2 launch jgb_rover_navigation navigation.launch.py
  ros2 run jgb_rover_navigation nav_goals_test --goals 10 --seed 1 --out results/navigation/goals.json
"""
import argparse
import json
import math
import os
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from jgb_rover_bringup.drive_tools import DriveHarness, load_spec, wrap
from jgb_rover_bringup.world_geometry import load_world
from jgb_rover_navigation.footprint import footprint_polygon
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.utilities import remove_ros_args

ROOMS = [(-2.7, 2.7, -2.2, 2.2), (3.4, 4.8, -1.2, 1.2)]      # x0, x1, y0, y1 of the two rooms, inside the walls


def surface_points(boxes, circles, step=0.01):
    pts = []
    for b in boxes:
        c = b.corners()
        for p, q in zip(c, np.roll(c, -1, axis=0)):
            n = max(2, int(np.linalg.norm(q - p) / step) + 1)
            pts.append(p + np.linspace(0, 1, n)[:, None] * (q - p))
    for o in circles:
        a = np.linspace(0, 2 * math.pi, max(12, int(2 * math.pi * o.r / step)), endpoint=False)
        pts.append(np.stack([o.x + o.r * np.cos(a), o.y + o.r * np.sin(a)], axis=1))
    return np.vstack(pts)


def polygon_gap(poly, pts):
    """Smallest signed distance of points to a convex counter-clockwise polygon (negative = inside)."""
    a, b = poly, np.roll(poly, -1, axis=0)
    e = b - a
    rel = pts[:, None, :] - a[None]
    t = np.clip((rel * e).sum(-1) / (e * e).sum(-1), 0, 1)
    dist = np.linalg.norm(rel - t[..., None] * e, axis=-1).min(axis=1)
    inside = np.all(e[:, 0] * rel[..., 1] - e[:, 1] * rel[..., 0] > 0, axis=1)
    return float(np.where(inside, -dist, dist).min())


def inside_any(x, y, boxes, circles):
    for b in boxes:
        dx, dy = x - b.x, y - b.y
        c, s = math.cos(b.yaw), math.sin(b.yaw)
        if abs(c * dx + s * dy) < b.sx / 2 and abs(-s * dx + c * dy) < b.sy / 2:
            return True
    return any(math.hypot(x - o.x, y - o.y) < o.r for o in circles)


def sample_goals(n, seed, clearance, boxes, circles, pts):
    rng = np.random.default_rng(seed)
    goals = []
    while len(goals) < n:
        x0, x1, y0, y1 = ROOMS[1 if rng.random() < 0.25 else 0]
        x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        if inside_any(x, y, boxes, circles) or np.hypot(*(pts - [x, y]).T).min() < clearance:
            continue
        if goals and math.hypot(x - goals[-1][0], y - goals[-1][1]) < 1.0:
            continue                                         # a real drive between consecutive goals
        goals.append((x, y, rng.uniform(-math.pi, math.pi)))
    return goals


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', default='apartment')
    ap.add_argument('--goals', type=int, default=10)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--clearance', type=float, default=0.30, help='m, goal position to the nearest obstacle')
    ap.add_argument('--timeout', type=float, default=120.0, help='s of sim time per goal')
    ap.add_argument('--out', default='nav_goals.json')
    args = ap.parse_args(remove_ros_args()[1:])

    world = os.path.join(get_package_share_directory('jgb_rover_gazebo'), 'worlds', f'{args.world}.sdf')
    boxes, circles = load_world(world)
    pts = surface_points(boxes, circles)
    poly = np.array(footprint_polygon(load_spec()))
    if np.sum(poly[:, 0] * np.roll(poly[:, 1], -1) - np.roll(poly[:, 0], -1) * poly[:, 1]) < 0:
        poly = poly[::-1]

    rclpy.init()
    h = DriveHarness({'gt': '/ground_truth/odom'}, name='nav_goals_test')
    client = ActionClient(h, NavigateToPose, '/navigate_to_pose')
    h.wait_ready()
    if not client.wait_for_server(timeout_sec=60.0):
        raise SystemExit('no /navigate_to_pose: start navigation.launch.py')

    rows = []
    for i, (x, y, yaw) in enumerate(sample_goals(args.goals, args.seed, args.clearance, boxes, circles, pts)):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        i0, t0 = len(h.tracks['gt'].t), h.now_s()
        recoveries = [0]
        fut = client.send_goal_async(goal, feedback_callback=lambda m: recoveries.__setitem__(
            0, m.feedback.number_of_recoveries))
        rclpy.spin_until_future_complete(h, fut)
        handle, status = fut.result(), 'REJECTED'
        if handle.accepted:
            res = handle.get_result_async()
            wall = time.monotonic()
            while rclpy.ok() and not res.done() and h.now_s() - t0 < args.timeout and time.monotonic() - wall < 600:
                rclpy.spin_once(h, timeout_sec=0.1)
            if res.done():
                status = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                          GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(res.result().status, 'OTHER')
            else:
                status = 'TIMEOUT'
                rclpy.spin_until_future_complete(h, handle.cancel_goal_async(), timeout_sec=5.0)
        duration = h.now_s() - t0
        t_settle = h.now_s() + 1.0
        while h.now_s() < t_settle:
            rclpy.spin_once(h, timeout_sec=0.05)

        _, gx, gy, gyaw = (a[i0:] for a in h.tracks['gt'].arrays())
        gap = 0.8                                          # nothing within 0.8 m counts as 0.8
        for k in range(0, len(gx), 3):
            c, s = math.cos(gyaw[k]), math.sin(gyaw[k])
            rel = pts - [gx[k], gy[k]]
            near = rel[np.hypot(*rel.T) < 0.8]
            if len(near):
                gap = min(gap, polygon_gap(poly, near @ np.array([[c, -s], [s, c]])))
        row = {'goal': [round(x, 3), round(y, 3), round(yaw, 3)], 'status': status, 'recoveries': recoveries[0],
               'position_error_m': math.hypot(gx[-1] - x, gy[-1] - y),
               'heading_error_deg': math.degrees(abs(wrap(gyaw[-1] - yaw))),
               'time_s': duration, 'path_m': float(np.hypot(np.diff(gx), np.diff(gy)).sum()), 'min_gap_m': gap}
        rows.append(row)
        print(f'{i + 1:2d}/{args.goals} ({x:+.2f}, {y:+.2f}, {math.degrees(yaw):+4.0f} deg) {status:9s} '
              f'error {row["position_error_m"] * 100:5.1f} cm {row["heading_error_deg"]:5.1f} deg  '
              f'{duration:5.1f} s  {row["path_m"]:4.1f} m  gap {gap * 100:5.1f} cm  recoveries {recoveries[0]}', flush=True)

    # reached: Nav2 says so AND the true pose agrees AND nothing was touched
    ok = [r for r in rows if r['status'] == 'SUCCEEDED' and r['position_error_m'] < 0.15 and r['min_gap_m'] > 0]
    err = [r['position_error_m'] for r in rows if r['status'] == 'SUCCEEDED']
    summary = {'world': args.world, 'seed': args.seed, 'goals': len(rows), 'reached_without_contact': len(ok),
               'contacts': sum(r['min_gap_m'] <= 0 for r in rows),
               'position_error_m': {'mean': float(np.mean(err)), 'max': float(np.max(err))} if err else None,
               'min_gap_m': min(r['min_gap_m'] for r in rows), 'rows': rows}
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        json.dump(summary, f, indent=1)
    passed = len(ok) >= math.ceil(0.9 * len(rows))
    print(f'{len(ok)}/{len(rows)} reached without contact, smallest gap {summary["min_gap_m"] * 100:.1f} cm, '
          f'position error {summary["position_error_m"]} -> {args.out}\n{"PASS" if passed else "FAIL"}')
    h.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if passed else 1)


if __name__ == '__main__':
    main()

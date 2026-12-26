#!/usr/bin/env python3
"""How far down should the D435 tilt? Geometry only (no simulator): what the camera sees on the floor and how
close the arm comes to it, for a list of pitch angles.

The camera turns about camera_link (robot_spec.yaml camera_d435.origin_in_base_footprint); the bracket stays
where it is. x is measured from the drive axle (base_footprint), like everything in robot_spec.yaml.

  ros2 run jgb_rover_bringup camera_tilt_study.py --out results/camera_tilt/geometry.json
"""
import argparse
import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from jgb_rover_bringup.render_robot import arm_joints, expand_xacro, link_poses, origin_tf, stl_triangles


def floor_x(cam, angle_down, height=0.0):
    """x where a ray angle_down [rad] below horizontal reaches height; inf if it never comes down."""
    return cam[0] + (cam[2] - height) / math.tan(angle_down) if angle_down > 1e-6 else math.inf


def arm_vertices(root, joints):
    """Collision-mesh vertices of the arm in base_footprint."""
    poses, out = link_poses(root, joints), []
    for link in root.findall('link'):
        if not link.get('name').startswith('arm_'):
            continue
        for col in link.findall('collision'):
            mesh = col.find('geometry/mesh')
            if mesh is None:
                continue
            v = np.unique(stl_triangles(mesh.get('filename').replace('file://', '')).reshape(-1, 3).round(5), axis=0)
            T = poses[link.get('name')] @ origin_tf(col)
            out.append(v @ T[:3, :3].T + T[:3, 3])
    return np.vstack(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pitch', type=float, nargs='+', default=[0, 15, 20, 22, 25, 27, 29, 32], help='deg down')
    ap.add_argument('--pick-x', type=float, default=0.21, help='m, middle of the arm\'s floor reach (0.165-0.255)')
    ap.add_argument('--object-height', type=float, default=0.03)
    ap.add_argument('--out', default=None)
    args = ap.parse_args()

    desc = get_package_share_directory('jgb_rover_description')
    spec = yaml.safe_load(open(os.path.join(desc, 'config', 'robot_spec.yaml')))
    c = spec['camera_d435']
    cam = np.array(c['origin_in_base_footprint'])
    half_c = math.radians(c['real_spec']['color_vfov_deg']) / 2
    half_d = math.radians(c['real_spec']['depth_vfov_deg']) / 2
    size, centre = np.array(c['body']['size']), np.array(c['body']['centre_in_camera_link'])
    corners = centre + size / 2 * np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])

    root = ET.fromstring(expand_xacro(['arm:=true']))
    arm = {pose: arm_vertices(root, arm_joints(spec, pose)) for pose in ('stowed', 'front_pick')}
    bracket = np.unique(stl_triangles(os.path.join(desc, 'meshes', 'd435_bracket.stl')).reshape(-1, 3), axis=0)
    tip = link_poses(root, arm_joints(spec, 'front_pick'))['arm_gripper_frame_link'][:3, 3]

    rows = []
    print(f'{"deg":>4} | {"colour floor":>13} | {"depth floor":>13} | {"blind drive":>11} | body lowest, front | '
          f'arm clearance stowed / front_pick | tip in view')
    for deg in args.pitch:
        p = math.radians(deg)
        R = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        body = corners @ R.T + cam
        clear = {}
        for pose, v in arm.items():
            local = (v - cam) @ R - centre
            clear[pose] = 1e3 * float(np.linalg.norm(np.maximum(np.abs(local) - size / 2, 0), axis=1).min())
        d = tip - cam
        tip_down = math.atan2(-d[2], d[0])
        near_d = floor_x(cam, p + half_d)
        axis_depth = float((np.array([near_d, 0, 0]) - cam) @ R[:, 0])
        row = {
            'pitch_deg': deg,
            'colour_floor_x_m': [floor_x(cam, p + half_c), floor_x(cam, p - half_c)],
            'depth_floor_x_m': [near_d, floor_x(cam, p - half_d)],
            'depth_at_nearest_floor_m': axis_depth,
            'object_leaves_colour_at_x_m': floor_x(cam, p + half_c, args.object_height),
            'blind_drive_m': max(0.0, floor_x(cam, p + half_c) - args.pick_x),
            'top_colour_ray_deg_up': deg * -1 + math.degrees(half_c),
            'body_lowest_z_m': float(body[:, 2].min()), 'body_highest_z_m': float(body[:, 2].max()),
            'body_x_m': [float(body[:, 0].min()), float(body[:, 0].max())],
            'arm_to_camera_body_mm': clear,
            'fingertip_in_colour_view': abs(tip_down - p) < half_c, 'fingertip_in_depth_view': abs(tip_down - p) < half_d,
        }
        rows.append(row)
        rng = lambda r: f'{r[0]:.2f}-{r[1]:.2f}' if math.isfinite(r[1]) else f'{r[0]:.2f}-far'   # noqa: E731
        print(f'{deg:4.0f} | {rng(row["colour_floor_x_m"]):>13} | {rng(row["depth_floor_x_m"]):>13} | '
              f'{row["blind_drive_m"] * 100:8.1f} cm | {row["body_lowest_z_m"]:.3f}, {row["body_x_m"][1]:.3f}      | '
              f'{clear["stowed"]:6.1f} / {clear["front_pick"]:5.1f} mm               | '
              f'colour {row["fingertip_in_colour_view"]}, depth {row["fingertip_in_depth_view"]}')
    fixed = {pose: 1e3 * min(float(np.linalg.norm(bracket - q, axis=1).min()) for q in v)
             for pose, v in arm.items()}
    print(f'arm to the fixed bracket (vertex to vertex): {fixed}; bracket z {bracket[:, 2].min():.4f}-'
          f'{bracket[:, 2].max():.4f} x {bracket[:, 0].min():.4f}-{bracket[:, 0].max():.4f}; fingertip {tip.round(3)}')
    if args.out:
        os.makedirs(os.path.dirname(args.out) or '.', exist_ok=True)
        clean = json.loads(json.dumps(rows), parse_constant=lambda _: None)      # Infinity -> null = sees the horizon
        json.dump({'pick_x_m': args.pick_x, 'object_height_m': args.object_height, 'rows': clean},
                  open(args.out, 'w'), indent=1)


if __name__ == '__main__':
    main()

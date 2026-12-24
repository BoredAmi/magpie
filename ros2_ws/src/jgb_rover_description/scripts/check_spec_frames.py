#!/usr/bin/env python3
"""Every frame robot_spec.yaml defines vs the expanded URDF: PASS / FAIL per frame, exit code 1 on any FAIL.

Positions are compared in base_footprint (forward kinematics through the URDF at zero joint angles),
tolerance 1 mm; orientations 0.1 deg. Wheel / caster radii and the wheel axis are checked too.

  ros2 run jgb_rover_description check_spec_frames.py                    # default xacro args
  ros2 run jgb_rover_description check_spec_frames.py arm:=false         # extra args go to xacro
"""
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

POS_TOL = 0.001          # m
ANG_TOL = math.radians(0.1)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def to_rpy(R):
    return np.array([math.atan2(R[2, 1], R[2, 2]), math.asin(-max(-1.0, min(1.0, R[2, 0]))),
                     math.atan2(R[1, 0], R[0, 0])])


def transform(el):
    T = np.eye(4)
    o = el.find('origin') if el is not None else None
    if o is not None:
        T[:3, :3] = rpy_matrix(*[float(v) for v in o.get('rpy', '0 0 0').split()])
        T[:3, 3] = [float(v) for v in o.get('xyz', '0 0 0').split()]
    return T


class Urdf:
    def __init__(self, xml):
        self.root = ET.fromstring(xml)
        self.joints = {j.find('child').get('link'): j for j in self.root.findall('joint')}
        self.links = {l.get('name'): l for l in self.root.findall('link')}

    def pose(self, link, base='base_footprint'):
        """4x4 pose of link in base at zero joint angles."""
        T = np.eye(4)
        while link != base:
            if link not in self.joints:
                raise KeyError(f'{link} is not below {base}')
            j = self.joints[link]
            T = transform(j) @ T
            link = j.find('parent').get('link')
        return T

    def joint_by_name(self, name):
        return next((j for j in self.root.findall('joint') if j.get('name') == name), None)


class Report:
    def __init__(self):
        self.fails = 0
        self.rows = 0

    def line(self, ok, what, detail):
        self.rows += 1
        self.fails += 0 if ok else 1
        print(f'{"PASS" if ok else "FAIL"}  {what:44s} {detail}')

    def pos(self, what, urdf_xyz, spec_xyz):
        d = np.asarray(urdf_xyz, float) - np.asarray(spec_xyz, float)
        err = float(np.linalg.norm(d))
        self.line(err <= POS_TOL, what, f'urdf {fmt(urdf_xyz)}  spec {fmt(spec_xyz)}  err {err * 1000:.2f} mm')

    def rot(self, what, urdf_R, spec_rpy):
        dR = urdf_R.T @ rpy_matrix(*spec_rpy)
        err = math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2)))
        self.line(err <= ANG_TOL, what, f'urdf rpy {fmt(to_rpy(urdf_R), 4)}  spec {fmt(spec_rpy, 4)}  '
                                        f'err {math.degrees(err):.3f} deg')

    def val(self, what, urdf_v, spec_v, tol=POS_TOL, unit='mm', scale=1000):
        err = abs(urdf_v - spec_v)
        self.line(err <= tol, what, f'urdf {urdf_v:.4f}  spec {spec_v:.4f}  err {err * scale:.2f} {unit}')


def fmt(v, n=4):
    return '[' + ', '.join(f'{x:+.{n}f}' for x in v) + ']'


def collision_radius(link_el, kind):
    for c in link_el.findall('collision'):
        g = c.find('geometry')
        if g is not None and g.find(kind) is not None:
            return float(g.find(kind).get('radius')), transform(c)
    return None, None


def main():
    share = get_package_share_directory('jgb_rover_description')
    spec = yaml.safe_load(open(os.path.join(share, 'config', 'robot_spec.yaml')))
    xacro_args = sys.argv[1:]
    xml = subprocess.check_output(['xacro', os.path.join(share, 'urdf', 'jgb_rover.urdf.xacro')] + xacro_args)
    u = Urdf(xml)
    r = Report()
    print(f'robot_spec.yaml vs URDF ({u.root.get("name")}), tolerance {POS_TOL * 1000:.0f} mm / '
          f'{math.degrees(ANG_TOL):.1f} deg, xacro args: {" ".join(xacro_args) or "(defaults)"}\n')

    r.pos('base_link', u.pose('base_link')[:3, 3], spec['base_link']['origin_in_base_footprint'])

    d = spec['drive']
    for side in ('left', 'right'):
        link = f'{side}_wheel_link'
        r.pos(f'{link} (wheel centre)', u.pose(link)[:3, 3], d[f'{side}_wheel_centre'])
        axis_el = u.joints[link].find('axis')
        axis = [float(v) for v in axis_el.get('xyz').split()]
        r.line(np.allclose(axis, d['wheel_joint_axis']), f'{side}_wheel_joint axis', f'urdf {axis}  spec {d["wheel_joint_axis"]}')
        rad, _ = collision_radius(u.links[link], 'cylinder')
        if rad is None:
            rad, _ = collision_radius(u.links[link], 'sphere')
        r.val(f'{link} collision radius', rad, d['wheel_radius'])
    sep = abs(u.pose('left_wheel_link')[1, 3] - u.pose('right_wheel_link')[1, 3])
    r.val('wheel separation', sep, d['wheel_separation'])

    c = spec['casters']
    for name in ('front', 'rear'):
        link = f'caster_{name}_link'
        rad, Tc = collision_radius(u.links[link], 'sphere')
        centre = (u.pose(link) @ Tc)[:3, 3]
        xy = c[f'{name}_swivel_axis_xy']
        r.pos(f'{link} sphere centre', centre, [xy[0], xy[1], c['wheel_radius']])
        r.val(f'{link} sphere radius', rad, c['wheel_radius'])

    for key in ('imu', 'temperature_sensor'):
        s = spec[key]
        T = u.pose(s['frame'])
        r.pos(f'{s["frame"]} ({key})', T[:3, 3], s['origin_in_base_footprint'])
        r.rot(f'{s["frame"]} orientation', T[:3, :3], s.get('rpy', [0, 0, 0]))

    cam = spec['camera_d435']
    T = u.pose(cam['frame'])
    r.pos(f'{cam["frame"]} (camera_d435)', T[:3, 3], cam['origin_in_base_footprint'])
    pitch_arg = next((a.split(':=')[1] for a in xacro_args if a.startswith('camera_pitch:=')), None)
    pitch = float(pitch_arg) if pitch_arg is not None else cam['pitch_down_default']
    r.rot(f'{cam["frame"]} orientation (pitch down {math.degrees(pitch):.1f} deg)', T[:3, :3], [0, pitch, 0])
    # optical frames: z forward, x right, y down (REP 103) relative to camera_link
    for opt in ('camera_optical_frame', 'camera_depth_optical_frame', 'camera_color_optical_frame'):
        if opt in u.links:
            Ro = (np.linalg.inv(T) @ u.pose(opt))[:3, :3]
            r.rot(f'{opt} in camera_link', Ro, [-math.pi / 2, 0, -math.pi / 2])

    arm = spec['arm_so101']
    arm_on = 'arm_base_link' in u.links
    if arm_on:
        T = u.pose('arm_base_link')
        b = arm['base_link_in_base_footprint']
        r.pos('arm_base_link (arm_so101 mount)', T[:3, 3], b['xyz'])
        r.rot('arm_base_link orientation', T[:3, :3], b['rpy'])
        pan = u.pose('arm_shoulder_link')[:3, 3]
        r.pos('arm_shoulder_pan axis (x, y)', [pan[0], pan[1], 0], arm['shoulder_pan_axis_xy'] + [0])
        for jn in arm['joints']:
            r.line(u.joint_by_name('arm_' + jn) is not None, f'joint arm_{jn}', 'present' if u.joint_by_name('arm_' + jn) is not None else 'MISSING')
    else:
        print('SKIP  arm_so101                                    arm not in this URDF (arm:=false)')

    lid = spec['lidar']
    model = next((a.split(':=')[1] for a in xacro_args if a.startswith('lidar:=')), 'none')
    if model != 'none':
        seat, m = lid['seat'], lid['models'][model]
        T = u.pose(lid['frame'])
        r.pos(f'{lid["frame"]} (lidar {model}, scan plane)', T[:3, 3],
              seat['lidar_centre_xy'] + [seat['top_z'] + m.get('plate', {}).get('thickness', 0.0) + m['scan_plane_above_base']])
        r.rot(f'{lid["frame"]} orientation', T[:3, :3], [0, 0, m['yaw']])
    else:
        r.line(lid['frame'] not in u.links, 'lidar', f'none in the URDF (lidar:=none; spec fitted: {lid["fitted"]})')

    print(f'\n{r.rows - r.fails}/{r.rows} PASS' + (f', {r.fails} FAIL' if r.fails else ''))
    sys.exit(1 if r.fails else 0)


if __name__ == '__main__':
    main()

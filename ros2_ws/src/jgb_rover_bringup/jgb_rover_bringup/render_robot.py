"""Render the robot (URDF visual meshes) to a PNG with matplotlib, for a given set of joint angles.

No RViz or display needed: forward kinematics straight from the expanded URDF, STL meshes drawn as
shaded triangles. Used by arm_pose_test.py and for the README picture:

    python3 -m jgb_rover_bringup.render_robot out.png --pose stowed
"""
import argparse
import math
import os
import struct
import subprocess
import xml.etree.ElementTree as ET

import numpy as np


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, a):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def origin_tf(el):
    T = np.eye(4)
    o = el.find('origin') if el is not None else None
    if o is not None:
        T[:3, 3] = [float(v) for v in o.get('xyz', '0 0 0').split()]
        T[:3, :3] = rpy_matrix(*[float(v) for v in o.get('rpy', '0 0 0').split()])
    return T


def stl_triangles(path):
    d = open(path, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', 9), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(float)


def expand_xacro(xacro_args=()):
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory('jgb_rover_description')
    return subprocess.check_output(['xacro', os.path.join(share, 'urdf', 'jgb_rover.urdf.xacro'),
                                    *xacro_args]).decode()


def link_poses(root, joints):
    """World (root link) pose of every link for the joint angles in `joints` (name -> rad)."""
    children = {}
    for j in root.findall('joint'):
        children.setdefault(j.find('parent').get('link'), []).append(j)
    all_children = {j.find('child').get('link') for j in root.findall('joint')}
    base = [l.get('name') for l in root.findall('link') if l.get('name') not in all_children][0]
    poses = {base: np.eye(4)}
    stack = [base]
    while stack:
        parent = stack.pop()
        for j in children.get(parent, []):
            T = poses[parent] @ origin_tf(j)
            if j.get('type') in ('revolute', 'continuous') and j.get('name') in joints:
                ax = j.find('axis')
                axis = [float(v) for v in ax.get('xyz').split()] if ax is not None else [1, 0, 0]
                R = np.eye(4)
                R[:3, :3] = axis_angle(axis, joints[j.get('name')])
                T = T @ R
            child = j.find('child').get('link')
            poses[child] = T
            stack.append(child)
    return poses


def world_triangles(urdf_xml, joints, max_tris_per_mesh=20000):
    root = ET.fromstring(urdf_xml)
    materials = {m.get('name'): m.find('color').get('rgba') for m in root.findall('material')
                 if m.find('color') is not None}
    poses = link_poses(root, joints)
    tris, colors = [], []
    cache = {}
    for link in root.findall('link'):
        for vis in link.findall('visual'):
            mesh = vis.find('geometry/mesh')
            if mesh is None:
                continue
            path = mesh.get('filename').replace('file://', '')
            if path not in cache:
                t = stl_triangles(path)
                step = max(1, len(t) // max_tris_per_mesh)
                cache[path] = t[::step]
            s = [float(v) for v in mesh.get('scale', '1 1 1').split()]
            T = poses[link.get('name')] @ origin_tf(vis)
            v = cache[path] * np.array(s)
            tris.append(v @ T[:3, :3].T + T[:3, 3])
            mat = vis.find('material')
            rgba = None
            if mat is not None:
                c = mat.find('color')
                rgba = c.get('rgba') if c is not None else materials.get(mat.get('name'))
            colors.append([float(x) for x in (rgba or '0.8 0.8 0.8 1').split()])
    return tris, colors


def render(urdf_xml, joints, out_png, title='', views=((25, -60), (0, -90)), size=(12, 6)):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    tris, colors = world_triangles(urdf_xml, joints)
    allp = np.vstack([t.reshape(-1, 3) for t in tris])
    lo, hi = allp.min(0), allp.max(0)
    centre, half = (lo + hi) / 2, (hi - lo).max() / 2
    light = np.array([0.4, -0.5, 0.8]) / np.linalg.norm([0.4, -0.5, 0.8])
    fig = plt.figure(figsize=size)
    for i, (elev, azim) in enumerate(views):
        ax = fig.add_subplot(1, len(views), i + 1, projection='3d', proj_type='ortho')
        for t, c in zip(tris, colors):
            n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
            shade = 0.45 + 0.55 * np.abs(n @ light)
            fc = np.clip(np.outer(shade, c[:3]), 0, 1)
            ax.add_collection3d(Poly3DCollection(t, facecolors=fc, edgecolors='none'))
        ax.set_xlim(centre[0] - half, centre[0] + half)
        ax.set_ylim(centre[1] - half, centre[1] + half)
        ax.set_zlim(max(0.0, centre[2] - half), max(0.0, centre[2] - half) + 2 * half)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev, azim)
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.set_zlabel('z [m]')
    if title:
        fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def arm_joints(spec, pose, prefix='arm_'):
    return {prefix + k: float(v) for k, v in spec['arm_so101']['poses'][pose].items()}


def main():
    from jgb_rover_bringup.drive_tools import load_spec
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--pose', default='stowed', help='robot_spec arm_so101.poses entry')
    ap.add_argument('--title', default='')
    args = ap.parse_args()
    spec = load_spec()
    render(expand_xacro(['sim_gazebo:=false']), arm_joints(spec, args.pose), args.out,
           args.title or f'{spec["robot_name"]}, arm {args.pose}')
    print('wrote', args.out)


if __name__ == '__main__':
    main()

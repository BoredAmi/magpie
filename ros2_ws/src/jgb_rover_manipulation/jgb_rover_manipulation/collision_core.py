"""Clearance of the arm to the rover, the floor, itself and boxes, for batches of joint angles (no ROS imports).

The arm is its URDF collision meshes, sampled as surface points; the rover is the URDF's collision boxes, cylinders
and spheres. With points `spacing` apart, a clearance is overestimated by at most about half of it.
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import ConvexHull, cKDTree

from jgb_rover_bringup.render_robot import link_poses, origin_tf
from jgb_rover_manipulation.arm_ik_core import link_points


@dataclass
class Shape:
    name: str
    kind: str               # box | cylinder | sphere
    size: np.ndarray        # box: half sizes; cylinder: radius, half length; sphere: radius
    R: np.ndarray
    t: np.ndarray

    def distance(self, p):
        """Signed distance of points (..., 3) to the surface, negative inside."""
        q = np.abs((p - self.t) @ self.R)
        if self.kind == 'sphere':
            return np.linalg.norm(q, axis=-1) - self.size[0]
        if self.kind == 'cylinder':
            q = np.stack([np.hypot(q[..., 0], q[..., 1]), q[..., 2]], -1)
        d = q - self.size
        return np.linalg.norm(np.maximum(d, 0), axis=-1) + np.minimum(d.max(axis=-1), 0)


def box(name, size, centre, yaw=0.0):
    c, s = np.cos(yaw), np.sin(yaw)
    return Shape(name, 'box', np.asarray(size, float) / 2, np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]),
                 np.asarray(centre, float))


def rover_shapes(root, arm_prefix='arm_', wheel_size=None):
    """Collision primitives of everything except the arm, in the root frame.

    wheel_size = (radius, width): use the real cylinder where the URDF has a sphere for the simulator's tyre contact.
    """
    poses, out = link_poses(root, {}), []
    for link in root.findall('link'):
        name = link.get('name')
        if name.startswith(arm_prefix):
            continue
        for col in link.findall('collision'):
            T = poses[name] @ origin_tf(col)
            geo = col.find('geometry')[0]
            if geo.tag == 'box':
                kind, size = 'box', np.array([float(v) for v in geo.get('size').split()]) / 2
            elif geo.tag == 'cylinder':
                kind, size = 'cylinder', np.array([float(geo.get('radius')), float(geo.get('length')) / 2])
            elif geo.tag == 'sphere':
                kind, size = 'sphere', np.array([float(geo.get('radius'))])
            else:
                raise ValueError(f'{name}: collision geometry {geo.tag} is not supported')
            if 'wheel' in name and wheel_size is not None:
                kind, size = 'cylinder', np.array([wheel_size[0], wheel_size[1] / 2])
            out.append(Shape(col.get('name') or name, kind, size, T[:3, :3], T[:3, 3]))
    return out


class ArmClearance:
    """Moving arm links as point clouds. The base and shoulder only turn above the deck, so they are obstacles
    for the outer links but are not tested against the rover."""

    def __init__(self, ik, gripper_angle, spacing=0.004):
        self.ik = ik
        p = ik.prefix
        poses = link_poses(ik.root, {p + 'gripper': gripper_angle})
        jaw = next(j for j in ik.root.findall('joint') if j.get('name') == p + 'gripper').find('child').get('link')
        J = np.linalg.inv(poses[ik._links[4]]) @ poses[jaw]
        gripper = link_points(ik.root, ik._links[4], spacing)
        jaw_pts = link_points(ik.root, jaw, spacing) @ J[:3, :3].T + J[:3, 3]
        self.clouds = [link_points(ik.root, name, spacing) for name in ik._links[:4]] + [np.vstack([gripper, jaw_pts])]
        base_link = next(j for j in ik.root.findall('joint') if j.get('name') == ik.names[0]).find('parent').get('link')
        B = link_poses(ik.root, {})[base_link]
        self._base_tree = cKDTree(link_points(ik.root, base_link, spacing) @ B[:3, :3].T + B[:3, 3])
        self._trees = [cKDTree(c) for c in self.clouds[:2]]
        self._centre = [(c.min(axis=0) + c.max(axis=0)) / 2 for c in self.clouds]
        self._radius = [np.linalg.norm(c - m, axis=1).max() for c, m in zip(self.clouds, self._centre)]
        # corners of the finger ends (the lowest point is always one of them), gripper frame
        self.finger = []
        for pts in (ik.gripper._fixed, ik.gripper._in_frame(jaw, gripper_angle)):
            tip = pts[pts[:, 2] > pts[:, 2].max() - 0.02]
            self.finger.append(tip[ConvexHull(tip).vertices])

    def world(self, q):
        """Points of upper arm, forearm, wrist, gripper + jaw in the root frame: list of (N, P, 3)."""
        T = self.ik.fk(q)
        return [np.einsum('nij,pj->npi', T[i][:, :3, :3], self.clouds[i]) + T[i][:, None, :3, 3]
                for i in range(1, 5)]

    def finger_bottoms(self, q):
        """Lowest z of the fixed finger and of the moving jaw: (N, 2)."""
        F = self.ik.fk(q)[-1]
        return self.finger_drop(F[:, :3, :3]) + F[:, 2, 3, None]

    def finger_drop(self, R):
        """The same relative to the gripper frame's origin, from its orientation (N, 3, 3) alone."""
        return np.stack([(f @ R[:, 2, :].T).min(axis=0) for f in self.finger], -1)

    def to_shapes(self, q, world, shapes, far=0.05):
        """Smallest distance to each shape, capped at `far`: (N, len(shapes)). world: from world(q)."""
        T = self.ik.fk(q)
        out = np.full((len(world[0]), len(shapes)), far)
        for w, centre, radius, Ti in zip(world, self._centre[1:], self._radius[1:], T[1:5]):
            c = Ti[:, :3, :3] @ centre + Ti[:, :3, 3]
            for j, s in enumerate(shapes):
                near = np.flatnonzero(s.distance(c) - radius < far)     # the rest cannot be closer than `far`
                if len(near):
                    out[near, j] = np.minimum(out[near, j], s.distance(w[near]).min(axis=1))
        return out

    def to_itself(self, q, world, far=0.02):
        """Wrist and gripper to base, shoulder and upper arm; forearm to base; capped at `far`: (N,)."""
        T = self.ik.fk(q)
        out = np.full(len(world[0]), far)
        for k in range(len(out)):
            outer = np.vstack([world[2][k], world[3][k]])
            for i, tree in enumerate(self._trees):
                d = tree.query((outer - T[i][k, :3, 3]) @ T[i][k, :3, :3], distance_upper_bound=far)[0]
                out[k] = min(out[k], d.min())
            out[k] = min(out[k], self._base_tree.query(np.vstack([outer, world[1][k]]), distance_upper_bound=far)[0].min())
        return out

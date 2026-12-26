"""Closed-form inverse kinematics for picking things off the floor with the SO-101 arm (no ROS imports).

A grasp is: the point between the fingertips, the tilt of the gripper from vertical, and the yaw of the
object's long axis. Five numbers besides the yaw's 180 deg symmetry, five joints:

  pan          turns the vertical plane the arm works in,
  lift, elbow, wrist flex   move inside that plane: two set the position, the third the tilt,
  wrist roll   turns the jaws about the approach direction.

All lengths, axes and limits are read from the expanded URDF, the finger shapes from its collision meshes.

Gripper frame (<prefix>gripper_frame_link), as measured from the meshes:
  +z  the direction the fingers point (approach),
  -x  from the fixed finger towards the moving jaw (opening direction).
The origin is NOT between the fingers: it lies on the inner face of the FIXED finger, near its tip. The point
between the fingers is therefore half the opening away along -x and depends on the gripper angle; see
GripperGeometry.
"""
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

from jgb_rover_bringup.render_robot import axis_angle, link_poses, origin_tf, stl_triangles

JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll')
OK, TOO_FAR, TOO_CLOSE, NO_PAN = 0, 1, 2, 3
REASONS = {TOO_FAR: 'out of reach: too far for upper arm + forearm at this tilt',
           TOO_CLOSE: 'out of reach: too close to the shoulder at this tilt',
           NO_PAN: 'out of reach: too close to the pan axis'}


def surface_points(triangles, spacing):
    """Points on every triangle, no two neighbours further apart than about `spacing`."""
    out = []
    edge = np.linalg.norm(triangles - np.roll(triangles, 1, axis=1), axis=2).max(axis=1)
    n_div = np.maximum(1, np.ceil(edge / spacing)).astype(int)
    for n in np.unique(n_div):
        t = triangles[n_div == n]
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        keep = i + j <= n
        a, b = i[keep] / n, j[keep] / n
        w = np.stack([1 - a - b, a, b], axis=1)
        out.append(np.einsum('kv,tvd->tkd', w, t).reshape(-1, 3))
    p = np.vstack(out)
    _, first = np.unique(np.round(p / (0.8 * spacing)).astype(int), axis=0, return_index=True)
    return p[first]


def link_points(root, link_name, spacing=0.003):
    """Collision-mesh surface points of one link, in the link frame."""
    link = next(e for e in root.findall('link') if e.get('name') == link_name)
    out = []
    for col in link.findall('collision'):
        mesh = col.find('geometry/mesh')
        if mesh is None:
            continue
        scale = [float(v) for v in mesh.get('scale', '1 1 1').split()]
        T = origin_tf(col)
        tri = stl_triangles(mesh.get('filename').replace('file://', '')) * scale
        out.append(surface_points(tri, spacing) @ T[:3, :3].T + T[:3, 3])
    return np.vstack(out)


class GripperGeometry:
    """Where the two fingers are in the gripper frame, for any gripper angle. Measured from the meshes."""

    TIP_LENGTH = 0.010      # m of each finger, from its tip, that is taken as the gripping surface

    def __init__(self, root, prefix='arm_', spacing=0.001):
        self._root, self._prefix = root, prefix
        joint = next(j for j in root.findall('joint') if j.get('name') == prefix + 'gripper')
        self.limits = tuple(float(joint.find('limit').get(k)) for k in ('lower', 'upper'))
        self._jaw_link = joint.find('child').get('link')
        self._fixed = self._in_frame(joint.find('parent').get('link'), 0.0, spacing)
        self._jaw_pts = link_points(root, self._jaw_link, spacing)
        tip = self._fixed[self._fixed[:, 2] > self._fixed[:, 2].max() - self.TIP_LENGTH]
        self.fixed_face_x = float(tip[:, 0].min())
        self.fixed_tip_z = float(tip[:, 2].max())
        self.centre_y = float((tip[:, 1].min() + tip[:, 1].max()) / 2)
        angles = np.linspace(*self.limits, 60)
        gaps = np.array([self.gap(a) for a in angles])
        n = int(np.argmax(gaps)) + 1
        self._angles, self._gaps = angles[:n], np.maximum.accumulate(gaps[:n])

    def _in_frame(self, link, angle, spacing=None):
        poses = link_poses(self._root, {self._prefix + 'gripper': angle})
        T = np.linalg.inv(poses[self._prefix + 'gripper_frame_link']) @ poses[link]
        p = link_points(self._root, link, spacing) if spacing else self._jaw_pts
        return p @ T[:3, :3].T + T[:3, 3]

    def jaw_tip(self, angle):
        """Points of the moving jaw's gripping surface in the gripper frame."""
        p = self._in_frame(self._jaw_link, angle)
        return p[p[:, 2] > p[:, 2].max() - self.TIP_LENGTH]

    def gap(self, angle):
        """Free width between the fingertips [m]."""
        return self.fixed_face_x - float(self.jaw_tip(angle)[:, 0].max())

    @property
    def gap_range(self):
        return float(self._gaps[0]), float(self._gaps[-1])

    def angle_for_gap(self, gap):
        """Gripper joint angle that leaves `gap` metres between the fingertips."""
        lo, hi = self.gap_range
        if not lo <= gap <= hi:
            raise ValueError(f'gap {gap * 1e3:.1f} mm is outside {lo * 1e3:.1f}-{hi * 1e3:.1f} mm')
        return float(np.interp(gap, self._gaps, self._angles))

    def grasp_offset(self, gap):
        """The point between the fingertips, in the gripper frame."""
        return np.array([self.fixed_face_x - gap / 2, self.centre_y, 0.0])


@dataclass
class IKResult:
    ok: bool
    reason: str = ''
    joints: dict = field(default_factory=dict)      # URDF joint name -> rad; empty if not ok
    limit_margin: float = 0.0                       # rad, distance to the nearest joint limit
    pad_slope: float = 0.0                          # rad, how far the closing direction is from horizontal


def _rot_z(a):
    c, s, o, i = np.cos(a), np.sin(a), np.zeros_like(a), np.ones_like(a)
    return np.stack([np.stack([c, -s, o], -1), np.stack([s, c, o], -1), np.stack([o, o, i], -1)], -2)


class ArmIK:
    def __init__(self, urdf_xml, prefix='arm_'):
        self.root = ET.fromstring(urdf_xml)
        self.prefix = prefix
        self.names = [prefix + j for j in JOINTS]
        self.frame = prefix + 'gripper_frame_link'
        self.gripper = GripperGeometry(self.root, prefix)
        joints = {j.get('name'): j for j in self.root.findall('joint')}
        chain = [joints[n] for n in self.names]
        self.lower = np.array([float(j.find('limit').get('lower')) for j in chain])
        self.upper = np.array([float(j.find('limit').get('upper')) for j in chain])

        # joint origins and axes in the root frame with all joints at zero
        poses = link_poses(self.root, {})
        self._axis_local = [np.array([float(v) for v in j.find('axis').get('xyz').split()]) for j in chain]
        T = [poses[j.find('child').get('link')] for j in chain]
        self._pan_parent = poses[chain[0].find('parent').get('link')] @ origin_tf(chain[0])
        self._links = [j.find('child').get('link') for j in chain]
        self._fixed = [np.linalg.inv(T[i - 1]) @ T[i] if i else self._pan_parent for i in range(5)]
        self._tool = np.linalg.inv(T[4]) @ poses[self.frame]
        point = [t[:3, 3] for t in T]
        axis = [t[:3, :3] @ a for t, a in zip(T, self._axis_local)]
        frame = poses[self.frame]
        approach = frame[:3, 2]

        up = np.array([0.0, 0.0, 1.0])
        out = frame[:3, 3] - point[0]
        n = axis[1] - (axis[1] @ up) * up
        n /= np.linalg.norm(n)
        radial = np.cross(up, n)
        radial *= np.sign(radial @ out)
        n = np.cross(radial, up)                    # turning about n moves radial towards up
        self._sign = np.array([axis[0] @ up, axis[1] @ n, axis[2] @ n, axis[3] @ n, axis[4] @ approach])
        if np.any(np.abs(np.abs(self._sign) - 1) > 1e-6) or abs(approach @ n) > 1e-5:
            raise ValueError('not a pan / three parallel pitch joints / roll arm, this closed form does not apply')
        self._sign = np.round(self._sign)
        self._up, self._n0, self._radial0 = up, n, radial

        def flat(v):                                # vector -> complex number in the arm plane
            return complex(v @ radial, v @ up)
        self._pan_point = point[0]
        self._lift = flat(point[1] - point[0])
        self._upper = flat(point[2] - point[1])
        self._fore = flat(point[3] - point[2])
        self._alpha0 = math.atan2(approach @ up, approach @ radial)
        # roll axis point nearest the wrist flex axis -> fixed in the wrist link; gripper frame seen from it
        self._wrist_to_roll = flat(point[4] - point[3])
        self._roll_lateral = float((point[4] - point[0]) @ n)
        self._roll_in_frame = frame[:3, :3].T @ (point[4] - frame[:3, 3])
        self._x0 = frame[:3, 0]

    # ----------------------------------------------------------------- forward
    def fk(self, q):
        """Poses of the five moving links and the gripper frame for q (N, 5): list of (N, 4, 4) arrays."""
        q = np.atleast_2d(np.asarray(q, float))
        T = np.broadcast_to(np.eye(4), (len(q), 4, 4))
        out = []
        for i in range(5):
            k = self._axis_local[i] / np.linalg.norm(self._axis_local[i])
            K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
            R = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
            R[:, :3, :3] = (np.eye(3) + np.sin(q[:, i])[:, None, None] * K
                            + (1 - np.cos(q[:, i]))[:, None, None] * K @ K)
            T = T @ self._fixed[i] @ R
            out.append(T)
        return out + [T @ self._tool]

    def grasp_of(self, q, gap):
        """Inverse of solve: (point between the fingertips, tilt, yaw of the object's long axis mod pi)."""
        F = self.fk(q)[-1][0]
        point = F[:3, :3] @ self.gripper.grasp_offset(gap) + F[:3, 3]
        a = F[:3, 2]
        pan = self._sign[0] * np.asarray(q, float).ravel()[0]
        radial = axis_angle(self._up, pan) @ self._radial0
        long_axis = np.cross(F[:3, 0], self._up)    # horizontal and perpendicular to the closing direction
        return point, math.atan2(a @ radial, -a[2]), math.atan2(long_axis[1], long_axis[0]) % math.pi

    # ----------------------------------------------------------------- inverse
    def orientation(self, point, tilt, yaw, gap, flip):
        """Gripper orientation for a grasp; it does not depend on the grasp's height or on what the joints allow.

        Returns turn (N,) of the arm plane from its zero direction, R (N, 3, 3) of the gripper frame, the grasp
        point seen from the roll axis in the gripper frame (N, 3), and reached (N,): False too near the pan axis.
        """
        t = np.atleast_2d(np.asarray(point, float))
        n = len(t)
        tilt, yaw, gap, flip = (np.broadcast_to(np.asarray(v, float), (n,)) for v in (tilt, yaw, gap, flip))
        offset = np.stack([self.gripper.fixed_face_x - gap / 2, np.full(n, self.gripper.centre_y),
                           np.zeros(n)], -1) - self._roll_in_frame
        alpha = tilt - math.pi / 2                  # in-plane direction of the approach
        long_axis = np.stack([np.cos(yaw), np.sin(yaw), np.zeros(n)], -1)
        rel = t - self._pan_point
        dist = np.hypot(rel[:, 0], rel[:, 1])
        bearing = np.arctan2(rel[:, 1], rel[:, 0]) - math.atan2(self._radial0[1], self._radial0[0])

        def frame_at(turn):
            Rz = _rot_z(turn)
            normal = Rz @ self._n0
            a = np.cos(alpha)[:, None] * (Rz @ self._radial0) + np.sin(alpha)[:, None] * self._up
            x = np.cross(long_axis, a)
            x *= (flip / np.linalg.norm(x, axis=1))[:, None]
            R = np.stack([x, np.cross(a, x), a], -1)
            return R, normal, self._roll_lateral + np.einsum('ni,nij,nj->n', normal, R, offset)

        # The plane must pass the roll axis at its fixed sideways offset. The jaw offset from the roll axis
        # depends on the plane's own direction, hence the (fast) fixed-point iteration.
        turn = bearing.copy()
        for _ in range(25):
            side = frame_at(turn)[2]
            new = bearing + np.arcsin(np.clip(side / np.maximum(dist, 1e-9), -1, 1))
            done = np.abs(new - turn).max(initial=0) < 1e-9
            turn = new
            if done:
                break
        R, normal, side = frame_at(turn)
        reached = np.abs(np.einsum('ni,ni->n', rel, normal) - side) < 1e-6
        return turn, R, offset, reached

    def solve_batch(self, point, tilt, yaw, gap, flip=1.0, elbow=1.0):
        """Vectorised closed form, joint limits NOT applied. point (N, 3); the rest scalars or (N,).

        flip = +1 / -1: which finger is on which side; elbow = +1 / -1: the two elbow bends.
        Returns q (N, 5), status (N,) and the slope of the closing direction (N,).
        """
        t = np.atleast_2d(np.asarray(point, float))
        n = len(t)
        tilt, elbow = (np.broadcast_to(np.asarray(v, float), (n,)) for v in (tilt, elbow))
        turn, R, offset, reached = self.orientation(t, tilt, yaw, gap, flip)
        status = np.where(reached, OK, NO_PAN)
        alpha = tilt - math.pi / 2
        rel = t - self._pan_point
        Rz = _rot_z(turn)

        roll_point = rel - np.einsum('nij,nj->ni', R, offset)
        radial = Rz @ self._radial0
        flat = np.einsum('ni,ni->n', roll_point, radial) + 1j * roll_point[:, 2]
        bend = alpha - self._alpha0                 # total turn of the wrist link in the plane
        reach = flat - self._wrist_to_roll * np.exp(1j * bend) - self._lift
        l1, l2, d = abs(self._upper), abs(self._fore), np.abs(reach)
        status[(d > l1 + l2) & (status == OK)] = TOO_FAR
        status[(d < abs(l1 - l2)) & (status == OK)] = TOO_CLOSE
        cos_e = np.clip((d ** 2 - l1 ** 2 - l2 ** 2) / (2 * l1 * l2), -1, 1)
        inner = elbow * np.arccos(cos_e)            # direction of the forearm minus that of the upper arm
        first = np.angle(reach) - np.arctan2(l2 * np.sin(inner), l1 + l2 * np.cos(inner))
        q2 = first - np.angle(self._upper)
        q3 = inner - np.angle(self._fore) + np.angle(self._upper)
        q4 = bend - q2 - q3

        c, s = np.cos(bend)[:, None], np.sin(bend)[:, None]
        x0 = self._x0
        x_ref = c * x0 + s * np.cross(self._n0, x0) + (1 - c) * (self._n0 @ x0) * self._n0
        x_ref = np.einsum('nij,nj->ni', Rz, x_ref)
        x = R[:, :, 0]
        q5 = np.arctan2(np.einsum('ni,ni->n', np.cross(x_ref, x), R[:, :, 2]), np.einsum('ni,ni->n', x_ref, x))
        q = np.stack([turn, q2, q3, q4, q5], -1) * self._sign
        q = (q + math.pi) % (2 * math.pi) - math.pi
        return q, status, np.arcsin(np.clip(np.abs(x[:, 2]), 0, 1))

    def solutions(self, point, tilt, yaw, gap):
        """All four closed-form solutions of one grasp: (q (4, 5), status (4,), pad slope (4,))."""
        flip, elbow = np.array([1, 1, -1, -1.0]), np.array([1, -1, 1, -1.0])
        return self.solve_batch(np.tile(np.asarray(point, float), (4, 1)), tilt, yaw, gap, flip, elbow)

    def solve(self, point, tilt, yaw, gap, seed=None, limit_margin=0.0):
        """Joint angles for one grasp, or a result with ok = False and the reason.

        point: between the fingertips, root frame (base_footprint) [m].
        tilt:  of the approach from straight down [rad]; positive = fingers point away from the robot.
        yaw:   direction of the object's long axis on the floor [rad]; the jaws close across it.
        gap:   opening between the fingertips [m] for which `point` is the middle.
        seed:  5 joint angles; the solution closest to them wins. None: the one furthest from the limits.
        """
        if not np.all(np.isfinite([*point, tilt, yaw, gap])):
            return IKResult(False, 'target is not finite')
        if abs(tilt) >= math.pi / 2:
            return IKResult(False, 'tilt must be below 90 deg')
        q, status, slope = self.solutions(point, tilt, yaw, gap)
        if np.all(status != OK):
            return IKResult(False, REASONS[int(status[0])])
        margin = np.minimum(q - self.lower, self.upper - q)
        worst = margin.min(axis=1)
        valid = (status == OK) & (worst >= limit_margin)
        if not valid.any():
            k = int(np.argmax(np.where(status == OK, worst, -np.inf)))
            j = int(np.argmin(margin[k]))
            return IKResult(False, f'joint limit: {self.names[j]} would need {q[k, j]:.3f} rad '
                                   f'(range {self.lower[j]:.3f} to {self.upper[j]:.3f}, margin {limit_margin:.3f})')
        cost = -worst if seed is None else np.abs(q - np.asarray(seed, float)).max(axis=1)
        k = int(np.argmin(np.where(valid, cost, np.inf)))
        return IKResult(True, '', dict(zip(self.names, map(float, q[k]))), float(worst[k]), float(slope[k]))

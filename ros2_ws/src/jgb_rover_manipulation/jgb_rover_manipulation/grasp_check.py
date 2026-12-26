"""Can the arm pick an object of a given size at a given floor point? IK, floor, rover, object and self clearance,
for the grasp, the pre-grasp above it and the straight line between them (no ROS imports)."""
from dataclasses import dataclass

import numpy as np

from jgb_rover_manipulation.arm_ik_core import OK
from jgb_rover_manipulation.collision_core import ArmClearance, box

STATUS = ('ok', 'grasp_out_of_reach', 'pregrasp_out_of_reach', 'fingers_miss_object', 'hits_rover', 'hits_object',
          'hits_itself', 'hits_floor')
S = {name: i for i, name in enumerate(STATUS)}


@dataclass
class GraspSettings:
    object_width: float = 0.025     # m, between the jaws
    object_length: float = 0.040    # m, along the object's long axis
    side_margin: float = 0.012      # m, free space each side of the object before closing
    lift: float = 0.06              # m, pre-grasp height above the grasp
    floor_clearance: float = 0.003  # m, fingertips to floor
    min_overlap: float = 0.005      # m, each finger must reach at least this far below the object's top
    rover_clearance: float = 0.005  # m, every moving arm link to every rover collision shape
    object_clearance: float = 0.001
    self_clearance: float = 0.003
    limit_margin: float = 0.03      # rad, kept free at every joint limit
    path_fractions: tuple = (0.33, 0.67, 1.0)   # poses checked between the grasp (0) and the pre-grasp (1)

    @property
    def gap(self):
        return self.object_width + 2 * self.side_margin


class GraspChecker:
    def __init__(self, ik, shapes, settings=None, spacing=0.005):
        self.ik, self.shapes, self.cfg = ik, shapes, settings or GraspSettings()
        self.arm = ArmClearance(ik, ik.gripper.angle_for_gap(self.cfg.gap), spacing)

    def _ik(self, point, tilt, yaw, flip, elbow, limit_margin=None):
        q, status, slope = self.ik.solve_batch(point, tilt, yaw, self.cfg.gap, flip, elbow)
        m = self.cfg.limit_margin if limit_margin is None else limit_margin
        good = (status == OK) & np.all((q >= self.ik.lower + m) & (q <= self.ik.upper - m), axis=1)
        return q, good, slope

    def grasp_height(self, xy, height, tilt, yaw, flip):
        """Height of the grasp point: half the object's, or more if a fingertip would come too close to the floor.
        Also how far the shorter-reaching finger then goes below the object's top. (N,), (N,)."""
        _, R, _, _ = self.ik.orientation(np.column_stack([xy, np.zeros(len(xy))]), tilt, yaw, self.cfg.gap, flip)
        bottoms = self.arm.finger_drop(R) - (R[:, 2, :] @ self.ik.gripper.grasp_offset(self.cfg.gap))[:, None]
        z = np.maximum(height / 2, self.cfg.floor_clearance - bottoms.min(axis=1))
        return z, height - z - bottoms.max(axis=1)

    def check(self, xy, height, tilt, yaw, chunk=400):
        """xy (N, 2), the rest scalars or (N,). For each: the one of the 4 IK solutions x 2 retreat directions with the
        most clearance to the rover.

        Returns dict of arrays: status, kinematic (bool), q (N, 5), z, clearance [m] to the rover over the whole path
        (capped at 50 mm), retreat (0 = straight up, 1 = back along the gripper).
        """
        xy = np.atleast_2d(np.asarray(xy, float))
        n = len(xy)
        height, tilt, yaw = (np.broadcast_to(np.asarray(v, float), (n,)) for v in (height, tilt, yaw))
        res = {'status': np.full(n, S['grasp_out_of_reach']), 'kinematic': np.zeros(n, bool),
               'q': np.full((n, 5), np.nan), 'clearance': np.full(n, -np.inf), 'z': np.full(n, np.nan),
               'retreat': np.full(n, -1)}
        for elbow in (1.0, -1.0):
            for flip in (1.0, -1.0):
                for k in range(0, n, chunk):
                    i = np.arange(k, min(k + chunk, n))
                    self._check_chunk(res, i, xy[i], height[i], tilt[i], yaw[i], flip, elbow)
        return res

    def _check_chunk(self, res, idx, xy, height, tilt, yaw, flip, elbow):
        c = self.cfg
        z, depth = self.grasp_height(xy, height, tilt, yaw, flip)
        point = np.column_stack([xy, z])
        q, good, _ = self._ik(point, tilt, yaw, flip, elbow)
        if not good.any():
            return
        overlap = depth >= c.min_overlap
        k = np.flatnonzero(good)
        self._note(res, idx[k[~overlap[k]]], 'fingers_miss_object')
        k = k[overlap[k]]
        if not len(k):
            return
        # the grasp itself first: it is shared by both retreat directions
        why, grasp_room = self.collision(q[k], xy[k], height[k], yaw[k])
        for code in np.unique(why[why > 0]):
            self._note(res, idx[k[why == code]], STATUS[code])
        a = self.ik.fk(q[k])[-1][:, :3, 2]
        for retreat in (0, 1):
            step = np.array([0, 0, c.lift]) if retreat == 0 else -a * (c.lift / -a[:, 2])[:, None]
            path = [self._ik(point[k] + f * step, tilt[k], yaw[k], flip, elbow) for f in c.path_fractions]
            reach = np.all([p[1] for p in path], axis=0)
            self._note(res, idx[k[~reach]], 'pregrasp_out_of_reach')
            res['kinematic'][idx[k[reach]]] = True
            alive = np.flatnonzero(reach & (why == 0) & (grasp_room > res['clearance'][idx[k]]))
            room = grasp_room.copy()
            for p in path:
                if len(alive):
                    hit, clear = self.collision(p[0][alive], xy[k[alive]], height[k[alive]], yaw[k[alive]])
                    for code in np.unique(hit[hit > 0]):
                        self._note(res, idx[k[alive[hit == code]]], STATUS[code])
                    room[alive] = np.minimum(room[alive], clear)
                    alive = alive[hit == 0]
            alive = alive[room[alive] > res['clearance'][idx[k[alive]]]]
            win = k[alive]
            res['clearance'][idx[win]] = room[alive]
            res['status'][idx[win]] = 0
            res['q'][idx[win]], res['z'][idx[win]], res['retreat'][idx[win]] = q[win], z[win], retreat

    @staticmethod
    def _note(res, i, why):
        """Keep the reason of the attempt that got furthest."""
        i = i[res['status'][i] != 0]
        res['status'][i] = np.maximum(res['status'][i], S[why])

    def collision(self, q, xy=None, height=None, yaw=None, chunk=20):
        """(status code, clearance to the rover) per row of q, status 0 = free. The object is a box standing on the
        floor (left out if xy is None). Small chunks: the point clouds then stay in the processor's cache."""
        parts = [slice(k, k + chunk) for k in range(0, len(q), chunk)]
        if not parts:
            return np.zeros(0, int), np.zeros(0)
        done = [self._collision(q[p], *(None if xy is None else v[p] for v in (xy, height, yaw))) for p in parts]
        return np.concatenate([d[0] for d in done]), np.concatenate([d[1] for d in done])

    def _collision(self, q, xy, height, yaw):
        c, out = self.cfg, np.zeros(len(q), int)
        world = self.arm.world(q)
        lowest = np.min([w[:, :, 2].min(axis=1) for w in world], axis=0)
        out[lowest < c.floor_clearance - 1e-3] = S['hits_floor']
        clear = self.arm.to_shapes(q, world, self.shapes).min(axis=1)
        hit = clear < c.rover_clearance
        out[(out == 0) & hit] = S['hits_rover']
        if xy is not None:
            for k in np.flatnonzero(out == 0):
                obj = box('object', [c.object_length, c.object_width, height[k]], [*xy[k], height[k] / 2], yaw[k])
                if obj.distance(world[-1][k]).min() < c.object_clearance:
                    out[k] = S['hits_object']
        free = np.flatnonzero(out == 0)
        if len(free):
            out[free[self.arm.to_itself(q[free], [w[free] for w in world]) < c.self_clearance]] = S['hits_itself']
        return out, clear

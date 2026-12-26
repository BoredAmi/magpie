"""From a detected object to checked arm motions (no ROS imports)."""
import math
from dataclasses import dataclass, field

import numpy as np

from jgb_rover_manipulation.collision_core import box
from jgb_rover_manipulation.grasp_check import STATUS, GraspChecker, GraspSettings
from jgb_rover_tasks.approach_core import ELONGATED
from jgb_rover_tasks.tray_core import DROP_X, HEIGHT, tray_shapes

TILTS = np.radians([-10, -5, 0, 5, 10, 15, 20])
FOLDED = 0.6                        # rad from the stowed pose within which the arm may touch itself
OBJECT_ROOM = 0.02                  # m between the swinging gripper and the object: touching it moves it
ENOUGH_ROOM = 0.012                 # m to the rover; more than this is not worth tilting the gripper for
TURNS = np.radians([0, 6, -6])       # gripper off the object's direction, tried in this order
MAX_WIDTH = 0.055                   # m, leaves the free space beside the object that GraspSettings asks for


@dataclass
class GraspPlan:
    ok: bool
    reason: str = ''
    tilt: float = 0.0
    yaw: float = 0.0
    width: float = 0.0
    open_angle: float = 0.0         # gripper joint, before closing
    open_gap: float = 0.0           # m between the fingertips, before closing
    clearance: float = 0.0          # m, to the rover over the whole motion
    reach: list = field(default_factory=list)     # joint angles, first = stowed, last = above the object
    descend: list = field(default_factory=list)   # above the object -> grasp
    carry: list = field(default_factory=list)     # above the object -> carrying pose


@dataclass
class PlacePlan:
    ok: bool
    reason: str = ''
    path: list = field(default_factory=list)      # carrying pose -> above the tray
    clearance: float = 0.0          # m, arm and held object to rover and tray
    open_angle: float = 0.0


def held_points(size, spare=0.02):
    """Points of an object between the fingers, gripper frame. It may be held up to `spare` off its middle."""
    width, half, height = size[1], size[0] / 2 + (spare if size[0] > 0.06 else 0.0), size[2]
    g = np.meshgrid(np.linspace(-width, 0, 4), np.linspace(-half, half, 13), np.linspace(-height / 2, height / 2, 4))
    return np.stack(g, -1).reshape(-1, 3)


def joint_path(a, b, step=0.05):
    n = max(1, int(math.ceil(np.abs(np.subtract(b, a)).max() / step)))
    return [np.asarray(a) + (np.asarray(b) - a) * k / n for k in range(n + 1)]


class GraspPlanner:
    def __init__(self, ik, shapes, stowed, carry):
        """Joint angles (5,). The arm moves stowed -> above the object -> grasp -> above -> carry. Never through
        front_pick: there the fingertips are 1 cm above the floor, right where the object is."""
        self.ik, self.shapes = ik, shapes
        self.stowed, self.carry = np.asarray(stowed, float), np.asarray(carry, float)

    def plan(self, position, size, yaw, label) -> GraspPlan:
        width, length, height = float(size[1]), float(size[0]), float(size[2])
        if width > MAX_WIDTH:
            return GraspPlan(False, f'too wide for the gripper: {1e3 * width:.0f} mm')
        cfg = GraspSettings(object_width=width, object_length=length)
        checker = GraspChecker(self.ik, self.shapes, cfg)
        first = None
        for turn in TURNS:         # there are directions, 2-3 deg wide, where one arm posture ends before the next begins
            plan = self._plan_at(checker, cfg, position, height, yaw + turn, label)
            if plan.ok:
                return plan
            first = first or plan
        return first

    def _plan_at(self, checker, cfg, position, height, yaw, label) -> GraspPlan:
        yaws = np.array([yaw] if label == ELONGATED else [yaw, yaw + math.pi / 2])
        tilt, turn = (a.ravel() for a in np.meshgrid(TILTS, yaws))
        res = checker.check(np.tile(position[:2], (len(tilt), 1)), height, tilt, turn)
        good = np.flatnonzero(res['status'] == 0)
        if not len(good):
            return GraspPlan(False, 'no grasp: ' + STATUS[int(res['status'].max())])
        why = ''
        # Upright first: tilted fingers do not close level and squeeze a ball out. 1 deg costs as much as 0.5 mm.
        score = np.minimum(res['clearance'], ENOUGH_ROOM) - 0.0005 * np.degrees(np.abs(tilt))
        for k in good[np.argsort(-score[good], kind='stable')]:
            plan = self._motion(checker, cfg, position, res, k, tilt[k], turn[k])
            if plan.ok:
                return plan
            why = why or plan.reason
        return GraspPlan(False, why)

    def _motion(self, checker, cfg, position, res, k, tilt, yaw):
        point = np.array([position[0], position[1], res['z'][k]])
        seed, above = res['q'][k], []
        if res['retreat'][k] == 0:
            step = np.array([0.0, 0.0, cfg.lift])
        else:
            a = self.ik.fk(seed)[-1][0][:3, 2]
            step = -a * (cfg.lift / -a[2])
        for f in np.linspace(0.0, 1.0, 9):                         # from the grasp upwards
            s = self.ik.solve(point + f * step, tilt, yaw, cfg.gap, seed=seed)
            if not s.ok:
                return GraspPlan(False, s.reason)
            q = np.array([s.joints[j] for j in self.ik.names])
            if np.abs(q - seed).max() > 0.5:
                return GraspPlan(False, 'the way down would jump to another arm posture')
            seed = q
            above.append(q)
        reach = joint_path(self.stowed, above[-1])
        code, clear = checker.collision(np.array(reach))
        # Folded, the arm rests against itself. That is allowed only until it has opened, near the stowed pose.
        free = np.flatnonzero(code != STATUS.index('hits_itself'))
        opened = free[0] if len(free) else len(reach) - 1
        if np.abs(reach[opened] - self.stowed).max() > FOLDED or code[opened:].any():
            bad = STATUS[int(code[opened:].max())]
            return GraspPlan(False, f'the way from stowed is not free: {bad}')
        target = box('object', [cfg.object_length, cfg.object_width, 2 * position[2]], position, yaw)
        room = min(target.distance(checker.arm.world(np.array(reach)[k:k + 20])[-1]).min()
                   for k in range(0, len(reach), 20))
        if room < OBJECT_ROOM:
            return GraspPlan(False, f'the arm would pass {1e3 * room:.0f} mm from the object')
        carry = joint_path(above[-1], self.carry)
        code, clear_carry = checker.collision(np.array(carry))
        if code.any():
            return GraspPlan(False, f'the way to the carrying pose is not free: {STATUS[int(code.max())]}')
        return GraspPlan(True, '', float(tilt), float(yaw), cfg.object_width, self.ik.gripper.angle_for_gap(cfg.gap), cfg.gap,
                         float(min(res['clearance'][k], clear.min(), clear_carry.min())), reach, above[::-1], carry)


def plan_place(planner, tray, size, spacing=0.006) -> PlacePlan:
    """Move a held object (size: length, width, height) from the carrying pose to over the tray at tray (x, y, yaw)."""
    ik, shapes = planner.ik, planner.shapes + tray_shapes(*tray)
    checker = GraspChecker(ik, shapes, GraspSettings(object_width=size[1], object_length=size[0]), spacing)
    drop = np.array([tray[0] + DROP_X * math.cos(tray[2]), tray[1] + DROP_X * math.sin(tray[2]),
                     HEIGHT + 0.015 + size[2] / 2])
    held, best, why = held_points(size), None, 'over the tray is out of reach'
    for tilt in np.radians([0, 10, 20, 30]):
        for yaw in np.radians([0, 45, 90, 135]):
            s = ik.solve(drop, tilt, yaw, size[1], seed=planner.carry, limit_margin=0.03)
            if not s.ok:
                continue
            path = np.array(joint_path(planner.carry, [s.joints[j] for j in ik.names]))
            code, clear = checker.collision(path)
            if code.any():
                why = f'the way over the tray is not free: {STATUS[int(code.max())]}'
                continue
            F = ik.fk(path)[-1]
            points = np.einsum('nij,pj->npi', F[:, :3, :3], held) + F[:, None, :3, 3]
            room = min(float(clear.min()), *(float(s.distance(points).min()) for s in shapes))
            if room > 0.008 and (best is None or room > best.clearance):
                best = PlacePlan(True, '', list(path), room, ik.gripper.angle_for_gap(size[1] + 0.024))
            elif best is None:
                why = f'only {1e3 * room:.0f} mm between the object and the rover or the tray'
    return best or PlacePlan(False, why)


def grasp_state(gap, width, open_gap=None, min_gap=0.006) -> str:
    """What the opening between the closed fingers says: 'held', 'empty' or 'open' (did not close).

    With open_gap, the opening before closing, only that counts: a ball at a wall, half seen, looked 21 mm wide,
    was 40 mm wide and well held. Without it the width decides (then it must be the width as held).
    """
    if gap < min_gap:
        return 'empty'
    return 'open' if gap > (width + 0.015 if open_gap is None else open_gap - 0.001) else 'held'

#!/usr/bin/env python3
"""Where on the floor can the arm pick something up? Geometry only: IK + collision checks, no simulator, no dynamics.

  ros2 run jgb_rover_manipulation reachability_study --out results/reachability

Writes reachability.json, maps.npz and reachability.png. --plot-only redraws the picture from the first two.
All positions are in base_footprint (x forward from the drive axle, y left, z up from the floor).
A full run needs roughly 3 hours of processor time, shared between --jobs processes.
"""
import argparse
import json
import math
import os
import time
from multiprocessing import Pool

for _v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ.setdefault(_v, '1')                       # the work is split over processes, see --jobs

import numpy as np                                       # noqa: E402
from scipy.ndimage import distance_transform_edt         # noqa: E402

from jgb_rover_manipulation.arm_ik_core import OK, ArmIK                                   # noqa: E402
from jgb_rover_manipulation.collision_core import ArmClearance, box, rover_shapes          # noqa: E402
from jgb_rover_manipulation.grasp_check import STATUS, GraspChecker, GraspSettings         # noqa: E402

TILTS = (-10, 0, 10, 20, 30, 45, 60)                     # deg, coarse map
HEIGHTS = (0.01, 0.02, 0.03, 0.05)
YAWS = (0, 45, 90, 135)
FINE_HEIGHTS = (0.02, 0.03, 0.05)
FINE_TILTS = (-10, -5, 0, 5, 10, 15, 20)        # deg, search for the stopping point
FINE_YAWS = (0, 30, 60, 90, 120, 150)
_W = {}


def setup(xacro_args, settings):
    """One robot model per worker process."""
    from ament_index_python.packages import get_package_share_directory
    import yaml
    from jgb_rover_bringup.render_robot import expand_xacro
    path = os.path.join(get_package_share_directory('jgb_rover_description'), 'config', 'robot_spec.yaml')
    spec = yaml.safe_load(open(path))
    ik = ArmIK(expand_xacro(list(xacro_args)))
    shapes = rover_shapes(ik.root, wheel_size=(spec['drive']['wheel_radius'], spec['drive']['wheel_width']))
    _W.update(ik=ik, shapes=shapes, spec=spec, checker=GraspChecker(ik, shapes, settings))


def _job(a):
    r = _W['checker'].check(*a)
    return r['status'], r['kinematic'], r['clearance'], r['q'], r['z'], r['retreat']


def run_grid(pool, xs, ys, heights, tilts, yaws):
    """Check every combination. Arrays with axes (height, tilt, yaw, x, y)."""
    g = np.stack(np.meshgrid(heights, np.radians(tilts), np.radians(yaws), xs, ys, indexing='ij'), -1)
    flat = g.reshape(-1, 5)
    order = np.random.default_rng(0).permutation(len(flat))       # even load per job
    jobs = [flat[i] for i in np.array_split(order, max(1, len(flat) // 1000))]
    done = pool.map(_job, [(f[:, 3:5], f[:, 0], f[:, 1], f[:, 2]) for f in jobs], chunksize=1)
    out = []
    for k in range(6):
        v = np.concatenate([d[k] for d in done])
        w = np.empty_like(v)
        w[order] = v
        out.append(w.reshape(g.shape[:-1] + v.shape[1:]))
    return dict(zip(('status', 'kinematic', 'clearance', 'q', 'z', 'retreat'), out))


# --------------------------------------------------------------------------- stopping point
def best_disc(ok, xs, ys):
    """Largest disc of good cells. Centre and radius (to the nearest bad cell centre, minus half a cell)."""
    step = xs[1] - xs[0]
    d = distance_transform_edt(np.pad(ok, 1)) * step
    d = d[1:-1, 1:-1]
    if d.max() == 0:
        return None
    best = np.argwhere(d > d.max() - 1e-9)
    # equal discs: the one nearest the robot's centre line
    i, j = best[np.argmin(np.abs(ys[best[:, 1]]))]
    return {'x': float(xs[i]), 'y': float(ys[j]), 'radius': float(max(0.0, d[i, j] - step / 2))}


def extent(ok, xs, ys, x, y):
    """How far from (x, y) everything stays good along x and along y (+ and -), in whole cells."""
    i, j = int(np.argmin(np.abs(xs - x))), int(np.argmin(np.abs(ys - y)))
    if not ok[i, j]:
        return None

    def run(line, k):
        a = b = k
        while a > 0 and line[a - 1]:
            a -= 1
        while b < len(line) - 1 and line[b + 1]:
            b += 1
        return a, b
    a, b = run(ok[:, j], i)
    c, d = run(ok[i], j)
    return {'x': [float(xs[a]), float(xs[b])], 'y': [float(ys[c]), float(ys[d])]}


# --------------------------------------------------------------------------- does the arm touch the floor
def _flattest(tilts):
    return round(math.degrees(min(tilts, key=abs)), 1)


def floor_reach(bearings=(0, 45, 90, 135)):
    """Closed gripper, fingertips 1 mm above the floor, any tilt: range of distances per direction.

    Straight ahead (bearing 0) the distance is x; 90 = straight to the left. No pre-grasp, no object.
    """
    ik, out = _W['ik'], {}
    for name, margin, clearance in (('inside_joint_limits', 0.0, None), ('and_5mm_clear_of_rover', 0.0, 0.005),
                                    ('and_10mm_clear_and_0.03rad_margin', 0.03, 0.010)):
        s = GraspSettings(object_width=ik.gripper.gap_range[0] + 1e-4, side_margin=0.0, floor_clearance=0.001,
                          limit_margin=margin, rover_clearance=clearance or 0.0)
        c = GraspChecker(ik, _W['shapes'], s)
        out[name] = {}
        for b in bearings:
            r = np.arange(0.08, 0.42, 0.0025)
            tilt = np.radians(np.arange(-40, 80.1, 2.5))
            rr, tt = (v.ravel() for v in np.meshgrid(r, tilt, indexing='ij'))
            xy = np.column_stack([rr * math.cos(math.radians(b)), rr * math.sin(math.radians(b))])
            good = np.zeros(len(rr), bool)
            for yaw in (b, b + 90):
                for elbow in (1.0, -1.0):
                    for flip in (1.0, -1.0):
                        y = np.full(len(rr), math.radians(yaw))
                        z, _ = c.grasp_height(xy, np.zeros(len(rr)), tt, y, flip)
                        q, ok, _ = c._ik(np.column_stack([xy, z]), tt, y, flip, elbow)
                        ok &= ~good
                        if clearance is not None:
                            k = np.flatnonzero(ok)
                            for part in np.array_split(k, max(1, len(k) // 40)):
                                if len(part):
                                    ok[part] = c.collision(q[part])[0] == 0
                        good |= ok
            hit = rr[good]
            out[name][f'{b}_deg'] = None if not len(hit) else {
                'distance_m': [round(float(hit.min()), 4), round(float(hit.max()), 4)],
                'tilt_deg_at_nearest': _flattest(tt[good & (rr == hit.min())]),
                'tilt_deg_at_furthest': _flattest(tt[good & (rr == hit.max())])}
    return out


# --------------------------------------------------------------------------- drop-off tray
TRAY_DEPTH, TRAY_WIDTH, TRAY_WALL = 0.20, 0.30, 0.003


def tray_release(near_x, object_height, walls=np.arange(1, 26) * 0.02):
    """For each wall height: the steepest gripper (smallest tilt) that can release a held object over the rim, or None.

    The object is held at mid height, its underside 10 mm above the rim, its centre at least 35 mm inside the near and
    far wall; arm and open jaw 10 mm clear of the rim. The tray counts as a solid block up to the rim.
    """
    ik, cfg = _W['ik'], GraspSettings()
    w = cfg.object_width
    arms = [ArmClearance(ik, ik.gripper.angle_for_gap(g)) for g in (w, cfg.gap)]         # holding, then open
    xs = np.arange(near_x + 0.035, near_x + TRAY_DEPTH - 0.035 + 1e-9, 0.01)
    out = []
    for H in walls:
        solid = box('tray', [TRAY_DEPTH, TRAY_WIDTH, H], [near_x + TRAY_DEPTH / 2, 0, H / 2])
        found = None
        for tilt in range(0, 81, 10):
            g = np.stack(np.meshgrid(xs, np.radians([0, 45, 90, 135]), (1.0, -1.0), (1.0, -1.0), indexing='ij'),
                         -1).reshape(-1, 4)
            point = np.column_stack([g[:, 0], 0 * g[:, 0], np.full(len(g), H + 0.010 + object_height / 2)])
            ok = np.ones(len(g), bool)
            for dz in (0.02, 0.0):                          # also 2 cm higher, to arrive from above
                q, st, _ = ik.solve_batch(point + [0, 0, dz], math.radians(tilt), g[:, 1], w, g[:, 2], g[:, 3])
                ok &= (st == OK) & np.all((q >= ik.lower + cfg.limit_margin) & (q <= ik.upper - cfg.limit_margin), axis=1)
            i = np.flatnonzero(ok)
            for arm in arms:
                if len(i):
                    world = arm.world(q[i])
                    free = (arm.to_shapes(q[i], world, _W['shapes']) > cfg.rover_clearance).all(axis=1)
                    free &= arm.to_shapes(q[i], world, [solid])[:, 0] > 0.010
                    free &= arm.to_itself(q[i], world) > cfg.self_clearance
                    i = i[free]
            if len(i):
                found = {'wall_height_m': round(float(H), 3), 'smallest_tilt_deg': tilt,
                         'release_x_m': sorted({round(float(v), 3) for v in g[i, 0]})}
                break
        out.append(found or {'wall_height_m': round(float(H), 3), 'smallest_tilt_deg': None})
    return out


def _tray_job(a):
    return {'near_wall_x_m': round(float(a[0]), 3), 'object_height_m': a[1], 'walls': tray_release(*a)}


def run_trays(pool):
    return pool.map(_tray_job, [(x, h) for h in (0.02, 0.05) for x in (0.16, 0.18, 0.20, 0.22, 0.24)], chunksize=1)


# --------------------------------------------------------------------------- picture
def plot(out_dir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import BoundaryNorm, ListedColormap
    from matplotlib.patches import Circle, Rectangle

    info = json.load(open(os.path.join(out_dir, 'reachability.json')))
    m = np.load(os.path.join(out_dir, 'maps.npz'))
    xs, ys, status = m['x'], m['y'], m['status']
    rec = info['recommended_stop']
    kin = m['kinematic'].any(axis=1)                      # height, yaw, x, y: some tilt
    ok = (status == 0).any(axis=1)
    level = ok.sum(axis=1)                                # height, x, y: number of yaws
    value = np.where(level > 0, 1 + np.ceil(level * 3 / ok.shape[1]), np.where(kin.any(axis=1), 1, 0))
    cmap = ListedColormap(['#ffffff', '#dedcd4', '#a9cbe8', '#4d8fcb', '#14497f'])
    labels = ['out of reach', 'in reach, but the arm would hit something', 'some object directions',
              'most object directions', 'every object direction']
    lim = (-0.29, 0.29, -0.12, 0.30)
    n = len(info['heights_m'])
    fig, axes = plt.subplots(1, n, figsize=(3.7 * n, 4.6), sharey=True)
    step = xs[1] - xs[0]
    ext = [ys[0] - step / 2, ys[-1] + step / 2, xs[0] - step / 2, xs[-1] + step / 2]
    for k, ax in enumerate(axes):
        ax.imshow(value[k], origin='lower', extent=ext, cmap=cmap, norm=BoundaryNorm(np.arange(-0.5, 5), 5),
                  interpolation='nearest')
        for x0, y0, dx, dy in info['rover_outline_xywh']:
            ax.add_patch(Rectangle((y0, x0), dy, dx, fill=False, ec='#444444', lw=1))
        ax.text(0, 0.0, 'rover', ha='center', va='center', color='#444444', fontsize=9)
        ax.add_patch(Circle((rec['object_y_m'], rec['object_x_m']), rec['tolerance_radius_m'], fill=False, ec='#d9480f',
                            lw=1.8))
        ax.plot(rec['object_y_m'], rec['object_x_m'], '+', color='#d9480f', ms=7)
        ax.set_xlim(lim[1], lim[0])                       # +y (left) on the left
        ax.set_ylim(lim[2], lim[3])
        ax.set_aspect('equal')
        ax.set_title(f'object {info["heights_m"][k] * 100:.0f} cm high', fontsize=11)
        ax.set_xlabel('y [m], left is positive')
        for side in ('top', 'right'):
            ax.spines[side].set_visible(False)
    axes[0].set_ylabel('x [m] ahead of the drive axle')
    handles = [Rectangle((0, 0), 1, 1, fc=c, ec='#999999', lw=0.5) for c in cmap.colors]
    handles.append(plt.Line2D([], [], marker='o', mfc='none', mec='#d9480f', mew=1.8, ls='', ms=10))
    fig.legend(handles, labels + ['recommended object position, with tolerance'], loc='lower center', ncol=3,
               frameon=False, fontsize=9)
    fig.suptitle('Where the arm can pick a small object off the floor (best gripper tilt at each point)', fontsize=12)
    fig.tight_layout(rect=(0, 0.13, 1, 0.98))
    fig.savefig(os.path.join(out_dir, 'reachability.png'), dpi=130)
    plt.close(fig)


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='results/reachability')
    ap.add_argument('--camera-pitch', type=float, default=0.436, help='rad down')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument('--plot-only', action='store_true')
    ap.add_argument('--extras-only', action='store_true', help='recompute only the floor reach and the tray')
    args = ap.parse_args()
    if args.plot_only:
        plot(args.out)
        return
    os.makedirs(args.out, exist_ok=True)
    xacro_args = ('sim_gazebo:=false', f'camera_pitch:={args.camera_pitch}', 'lidar:=rplidar_c1')
    cfg = GraspSettings()
    setup(xacro_args, cfg)
    ik, spec = _W['ik'], _W['spec']
    if args.extras_only:
        path = os.path.join(args.out, 'reachability.json')
        info = json.load(open(path))
        with Pool(args.jobs, setup, (xacro_args, cfg)) as pool:
            info.update(tray=run_trays(pool), floor_reach=floor_reach())
        json.dump(info, open(path, 'w'), indent=1)
        return
    xs, ys = np.arange(-20, 31) * 0.01, np.arange(-30, 31) * 0.01
    fx, fy = np.arange(26, 51) * 0.005, np.arange(-36, 37) * 0.005
    t0 = time.time()
    with Pool(args.jobs, setup, (xacro_args, cfg)) as pool:
        coarse = run_grid(pool, xs, ys, HEIGHTS, TILTS, YAWS)
        print(f'coarse map done, {time.time() - t0:.0f} s', flush=True)
        fine = run_grid(pool, fx, fy, FINE_HEIGHTS, FINE_TILTS, FINE_YAWS)
        print(f'fine map done, {time.time() - t0:.0f} s', flush=True)
        trays = run_trays(pool)
    reach = floor_reach()

    good = fine['status'] == 0                              # height, tilt, yaw, x, y
    stops = []
    for clearance in (0.005, 0.010, 0.015):
        g = good & (fine['clearance'] >= clearance)
        for hs in ((0.02, 0.03, 0.05), (0.03, 0.05), (0.02,), (0.03,), (0.05,)):
            sel = g[[FINE_HEIGHTS.index(h) for h in hs]]
            for yaw_rule in ('every', 'any'):
                pick = (lambda a: a.all(axis=1)) if yaw_rule == 'every' else (lambda a: a.any(axis=1))
                one_tilt = [best_disc(pick(sel[:, t]).all(axis=0), fx, fy) for t in range(len(FINE_TILTS))]
                t = max(range(len(FINE_TILTS)), key=lambda i: one_tilt[i]['radius'] if one_tilt[i] else -1)
                adaptive = pick(sel.any(axis=1)).all(axis=0)
                stops.append({'clearance_m': clearance, 'heights_m': hs, 'yaw': yaw_rule,
                              'best_tilt_per_grasp': best_disc(adaptive, fx, fy),
                              'one_fixed_tilt': dict(one_tilt[t], tilt_deg=FINE_TILTS[t]) if one_tilt[t] else None})

    # recommendation: 2-5 cm objects, any direction, 5 mm from the rover, tilt chosen per grasp
    hs = FINE_HEIGHTS
    mask = good.any(axis=1).all(axis=(0, 1))
    best = best_disc(mask, fx, fy)
    if best is None:
        raise SystemExit('no floor point works for all of ' + str(hs))
    i, j = int(np.argmin(np.abs(fx - best['x']))), int(np.argmin(np.abs(fy - best['y'])))
    per_grasp = []
    for a, h in enumerate(FINE_HEIGHTS):
        for y, yaw in enumerate(FINE_YAWS):
            c = np.where(good[a, :, y, i, j], fine['clearance'][a, :, y, i, j], -np.inf)
            t = int(np.argmax(c))
            if np.isfinite(c[t]):
                q = fine['q'][a, t, y, i, j]
                per_grasp.append({'height_m': h, 'yaw_deg': yaw, 'tilt_deg': FINE_TILTS[t],
                                  'tilts_that_work_deg': [FINE_TILTS[k] for k in np.flatnonzero(good[a, :, y, i, j])],
                                  'grasp_z_m': round(float(fine['z'][a, t, y, i, j]), 4),
                                  'clearance_m': round(float(c[t]), 4),
                                  'retreat': ('up', 'back')[int(fine['retreat'][a, t, y, i, j])],
                                  'q': [round(float(v), 4) for v in q]})
    counts = {f'{t}_deg': int(good[:, k, :, i, j].sum())
              for k, t in enumerate(FINE_TILTS)}
    cd = ArmClearance(ik, 0.0)
    pose = spec['arm_so101']['poses']['front_pick']
    q = np.array([[pose[n[len(ik.prefix):]] for n in ik.names]])
    bodies = spec['drive']
    info = {
        'camera_pitch_rad': args.camera_pitch, 'heights_m': HEIGHTS, 'tilts_deg': TILTS, 'yaws_deg': YAWS,
        'fine_grid': {'step_m': 0.005, 'heights_m': FINE_HEIGHTS, 'tilts_deg': FINE_TILTS, 'yaws_deg': FINE_YAWS},
        'settings': {**cfg.__dict__, 'gap': cfg.gap},
        'gripper': {'opens_along': '-x of arm_gripper_frame_link', 'approach': '+z of arm_gripper_frame_link',
                    'fixed_finger_face_x_m': ik.gripper.fixed_face_x, 'fixed_finger_tip_z_m': ik.gripper.fixed_tip_z,
                    'gap_m_at_angle_rad': {f'{a:.3f}': round(ik.gripper.gap(a), 4)
                                           for a in (ik.gripper.limits[0], 0.0, 0.3, 0.6, 1.0)}},
        'recommended_stop': {'object_x_m': best['x'], 'object_y_m': best['y'], 'tolerance_radius_m': best['radius'],
                             'for_heights_m': hs, 'for_yaw': 'every', 'extent_m': extent(mask, fx, fy, best['x'], best['y']),
                             'grasps_per_tilt_of_18': counts, 'grasps': per_grasp},
        'stopping_points': stops, 'floor_reach': reach, 'tray': trays,
        'front_pick_pose': {'fingertip_bottom_z_m': cd.finger_bottoms(q)[0].round(4).tolist(),
                            'clearance_m': {s.name: round(float(v), 4) for s, v in
                                            zip(_W['shapes'], cd.to_shapes(q, cd.world(q), _W['shapes'])[0])}},
        'status_counts': {f'{h}': {STATUS[s]: int((coarse['status'][a] == s).sum()) for s in range(len(STATUS))}
                          for a, h in enumerate(HEIGHTS)},
        'rover_outline_xywh': [[-0.5 * spec['footprint']['body_length_x'], -0.5 * spec['footprint']['body_width_y'],
                                spec['footprint']['body_length_x'], spec['footprint']['body_width_y']]]
        + [[c[0] - bodies['wheel_radius'], c[1] - bodies['wheel_width'] / 2, 2 * bodies['wheel_radius'],
            bodies['wheel_width']] for c in (bodies['left_wheel_centre'], bodies['right_wheel_centre'])]
        + [[0.5 * spec['footprint']['body_length_x'], -0.045,
            spec['footprint']['front_x'] - 0.5 * spec['footprint']['body_length_x'], 0.09]],
    }
    json.dump(info, open(os.path.join(args.out, 'reachability.json'), 'w'), indent=1)
    np.savez_compressed(os.path.join(args.out, 'maps.npz'), x=xs, y=ys, status=coarse['status'].astype(np.int8),
                        kinematic=coarse['kinematic'], fine_x=fx, fine_y=fy, fine_status=fine['status'].astype(np.int8),
                        fine_clearance=np.where(good, fine['clearance'], np.nan).astype(np.float32))
    plot(args.out)
    print(json.dumps({k: info[k] for k in ('recommended_stop', 'floor_reach', 'tray', 'front_pick_pose')}, indent=1))
    for s in stops:
        print(s)


if __name__ == '__main__':
    main()

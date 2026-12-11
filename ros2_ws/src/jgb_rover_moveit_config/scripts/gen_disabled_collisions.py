#!/usr/bin/env python3
"""Write config/disabled_collisions.yaml (the SRDF's disable_collisions list), like the MoveIt Setup Assistant.

Stage 1 (offline, always):
  Adjacent  each link with collision geometry and its nearest ancestor that has geometry
  Rigid     every pair of links that never move relative to each other: the rover body, its sensors, the
            arm base (all on fixed joints) and the drive wheels / casters (spheres, so turning changes nothing)
Stage 2 (--sample N, needs move_group running with the stage-1 SRDF):
  Always    pairs in collision in >= --always fraction of N random arm states (/check_state_validity)
  Pose:<n>  pairs touching in a named pose of robot_spec.yaml arm_so101.poses (the folded `stowed` pose rests
            the gripper on the shoulder; the Setup Assistant's "Default" category does the same for its default pose)
Pairs that are sometimes in collision are kept: those are real self-collisions to plan around.

  ros2 run jgb_rover_moveit_config gen_disabled_collisions.py --out <src>/config/disabled_collisions.yaml
  ros2 run jgb_rover_moveit_config gen_disabled_collisions.py --out ... --sample 2000
"""
import argparse
import itertools
import os
import random
import subprocess
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory


def offline_pairs(urdf_xml):
    root = ET.fromstring(urdf_xml)
    parent_joint = {j.find('child').get('link'): j for j in root.findall('joint')}
    geom = {l.get('name') for l in root.findall('link') if l.findall('collision')}

    def ancestors(link):
        while link in parent_joint:
            j = parent_joint[link]
            yield j, j.find('parent').get('link')
            link = j.find('parent').get('link')

    pairs = {}
    for link in sorted(geom):
        for _, anc in ancestors(link):
            if anc in geom:
                pairs[tuple(sorted((link, anc)))] = 'Adjacent'
                break

    def rigid(link):
        """True if the link does not move relative to the root (spheres on continuous joints count as rigid)."""
        spheres_only = all(c.find('geometry/sphere') is not None for c in
                           root.find(f"link[@name='{link}']").findall('collision'))
        for j, _ in ancestors(link):
            if j.get('type') == 'fixed':
                continue
            if j.get('type') == 'continuous' and spheres_only:
                continue
            return False
        return True

    body = sorted(l for l in geom if rigid(l))
    for a, b in itertools.combinations(body, 2):
        pairs.setdefault(tuple(sorted((a, b))), 'Rigid')
    return pairs, root


def sample_always(root, n, frac, group_joints, poses):
    import rclpy
    from moveit_msgs.msg import RobotState
    from moveit_msgs.srv import GetStateValidity
    from sensor_msgs.msg import JointState

    limits = {}
    for j in root.findall('joint'):
        if j.get('name') in group_joints and j.find('limit') is not None:
            limits[j.get('name')] = (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
    rclpy.init()
    node = rclpy.create_node('gen_disabled_collisions')
    cli = node.create_client(GetStateValidity, '/check_state_validity')
    if not cli.wait_for_service(timeout_sec=20.0):
        raise SystemExit('no /check_state_validity: start move_group.launch.py first')
    def contacts(names, values):
        req = GetStateValidity.Request()
        req.robot_state = RobotState(joint_state=JointState(name=list(names), position=[float(v) for v in values]))
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        return {tuple(sorted((c.contact_body_1, c.contact_body_2))): c.depth for c in fut.result().contacts}

    pose_pairs = {}
    for pname, pose in poses.items():
        for p, depth in contacts(['arm_' + k for k in pose], pose.values()).items():
            print(f'  pose {pname}: {p[0]} / {p[1]} touch, depth {depth * 1000:.1f} mm')
            pose_pairs.setdefault(p, f'Pose:{pname}')
    counts = {}
    for _ in range(n):
        req = GetStateValidity.Request()
        req.robot_state = RobotState(joint_state=JointState(
            name=list(limits), position=[random.uniform(*limits[k]) for k in limits]))
        req.group_name = ''
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        seen = {tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in fut.result().contacts}
        for p in seen:
            counts[p] = counts.get(p, 0) + 1
    node.destroy_node()
    rclpy.shutdown()
    for p, c in sorted(counts.items(), key=lambda kv: -kv[1]):
        print(f'  {p[0]:32s} {p[1]:32s} in collision {c / n * 100:5.1f} %')
    out = {p: 'Always' for p, c in counts.items() if c >= frac * n}
    for p, why in pose_pairs.items():
        out.setdefault(p, why)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--sample', type=int, default=0, help='random states for the Always check (0 = skip)')
    ap.add_argument('--always', type=float, default=0.95)
    args = ap.parse_args()

    desc = get_package_share_directory('jgb_rover_description')
    spec = yaml.safe_load(open(os.path.join(desc, 'config', 'robot_spec.yaml')))
    urdf = subprocess.check_output(['xacro', os.path.join(desc, 'urdf', 'jgb_rover.urdf.xacro'),
                                    'planning_padding:=true', 'arm:=true'])
    pairs, root = offline_pairs(urdf)
    if args.sample:
        joints = ['arm_' + j for j in spec['arm_so101']['joints']]
        for p, why in sample_always(root, args.sample, args.always, joints, spec['arm_so101']['poses']).items():
            pairs.setdefault(p, why)
    out = {'pairs': [[a, b, why] for (a, b), why in sorted(pairs.items())]}
    with open(args.out, 'w') as f:
        f.write('# Generated by scripts/gen_disabled_collisions.py; read by config/arm_rover.srdf.xacro.\n')
        yaml.safe_dump(out, f, default_flow_style=None, width=120)
    kinds = {}
    for why in pairs.values():
        kinds[why] = kinds.get(why, 0) + 1
    print(f'{len(pairs)} disabled pairs {kinds} -> {args.out}')


if __name__ == '__main__':
    main()

"""pick_object: drive up to the nearest detected object, pick it up and raise the arm to the carrying pose and back off.

Needs the bringup (arm controllers, EKF) and object_detector. The robot drives itself for up to about a metre:
nothing but the detected object may be in front of it, since this approach does not look at the scans.

  ros2 run jgb_rover_tasks pick_object                       # simulation
  ros2 run jgb_rover_tasks pick_object --real                # robot, wall clock
"""
import argparse
import json
import math
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import TwistStamped
from jgb_rover_bringup.drive_tools import load_spec
from jgb_rover_bringup.render_robot import expand_xacro
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from vision_msgs.msg import Detection3DArray

from jgb_rover_manipulation.arm_ik_core import ArmIK
from jgb_rover_manipulation.collision_core import rover_shapes
from jgb_rover_objects.ros_tools import from_msg, moved, transform_to_Rt
from jgb_rover_tasks.approach_core import TRAY_APPROACH, ApproachConfig, ObjectTrack, drive_command, in_reach
from jgb_rover_tasks.grasp_core import GraspPlanner, grasp_state, joint_path, plan_place
from jgb_rover_tasks.tray_core import MARKER_FRAME, TrayTrack, pose_from_marker

ARM_SPEED = 0.8                     # rad/s, fastest joint while the arm swings
CLOSE_SPEED = 0.020                 # m/s between the fingertips: a fast jaw knocks a ball away
BACK_OFF = 0.35                     # m, at most; and never further than it has just driven forward
DESCEND_S = 2.5                     # s for the last centimetres down, and up again


class PickFailed(RuntimeError):
    """stage: where it went wrong, for the statistics."""

    def __init__(self, stage, why):
        super().__init__(f'{stage}: {why}')
        self.stage, self.why = stage, why


class Picker(Node):
    def __init__(self, sim=True, camera_pitch=None):
        super().__init__('pick_object', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, sim)])
        spec = load_spec()
        self.ik = ArmIK(expand_xacro([] if camera_pitch is None else [f'camera_pitch:={camera_pitch}']))
        shapes = rover_shapes(self.ik.root, wheel_size=(spec['drive']['wheel_radius'], spec['drive']['wheel_width']))
        self.stowed, self.carry = ([spec['arm_so101']['poses'][p][n[len(self.ik.prefix):]] for n in self.ik.names]
                            for p in ('stowed', 'carry'))
        self.planner = GraspPlanner(self.ik, shapes, self.stowed, self.carry)
        self.cfg = ApproachConfig()
        self.gripper_joint = self.ik.prefix + 'gripper'
        self.joints, self.track, self.pending, self.sightings = {}, None, [], 0
        self.expected = None            # odom frame; only an object near this place is wanted
        self.held = None                # (length, width, height) of the object in the gripper
        self.way = []                   # joint angles from a safe pose to where the arm may be now
        self.came_from = None           # (x, y) in the odom frame where the last approach began
        self.abort = False              # set from another thread: stop as soon as possible
        self.tray, self.tray_stamp = TrayTrack(), None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints.update(zip(m.name, m.position)), 20)
        self.create_subscription(Detection3DArray, '/objects/detections', self.pending.append, 10)

    # ------------------------------------------------------------------ helpers
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, done, timeout, wall_factor=30.0):
        """True when done() became true within `timeout` s of node time; the wall clock limit catches a dead simulator.

        Simulation time stands still for this node while it computes (planning takes seconds) and then jumps. A jump
        does not count as waiting, otherwise the first check after planning would already be a timeout.
        """
        waited, last, w0 = 0.0, self.now_s(), time.monotonic()
        while rclpy.ok():
            if self.abort:
                raise PickFailed('cancelled', 'stopped on request')
            if done():
                return True
            now = self.now_s()
            waited, last = waited + min(max(now - last, 0.0), 0.25), now
            if waited > timeout or time.monotonic() - w0 > wall_factor * timeout + 10:
                return False
            rclpy.spin_once(self, timeout_sec=0.02)
        return False

    def sleep(self, seconds):
        self.spin_until(lambda: False, seconds)

    def wait_ready(self):
        end = time.monotonic() + 30.0
        while self.now_s() == 0.0 and time.monotonic() < end:      # simulation time has not arrived yet
            rclpy.spin_once(self, timeout_sec=0.05)
        if not (self.arm.wait_for_server(timeout_sec=30.0) and self.gripper.wait_for_server(timeout_sec=30.0)):
            raise PickFailed('start', 'no arm or gripper controller')
        if not self.spin_until(lambda: self.gripper_joint in self.joints and self.base_in_odom() is not None, 10.0):
            raise PickFailed('start', 'no joint states or no odom -> base_footprint')

    def base_in_odom(self, stamp=None):
        try:
            return transform_to_Rt(self.tf_buffer.lookup_transform('odom', 'base_footprint', stamp or Time()))
        except TransformException:
            return None

    def send(self, v=0.0, w=0.0):
        msg = TwistStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.cmd.publish(msg)

    # ------------------------------------------------------------------ seeing
    def use_detections(self, choose=False):
        """Feed new detections to the track. choose: start a track with the nearest object if there is none."""
        waiting = []
        for msg in self.pending:
            pose = self.base_in_odom(Time.from_msg(msg.header.stamp))
            if pose is None:
                if self.now_s() - Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 < 1.0:
                    waiting.append(msg)
                continue
            found = sorted(((float(np.hypot(*d.position[:2])), d) for d in map(from_msg, msg.detections)),
                           key=lambda f: f[0])
            for distance, d in found:
                o = moved(d, *pose)
                if self.track is None:
                    if choose and (self.expected is None
                                   or np.hypot(*(o.position[:2] - self.expected[:2])) < 0.15):
                        self.track = ObjectTrack(o.position, o.size, o.yaw, o.label, distance)
                        self.sightings += 1
                        break
                elif self.track.update(o.position, o.size, o.yaw, o.label, distance):
                    self.sightings += 1
                    break
        self.pending[:] = waiting

    def object_in_base(self):
        """(position, yaw) of the tracked object, now."""
        R, t = self.base_in_odom()
        return R.T @ (self.track.position - t), self.track.yaw - math.atan2(R[1, 0], R[0, 0])

    def look(self, timeout=5.0, sightings=5):
        self.track, self.sightings = None, 0
        self.pending.clear()

        def seen():
            self.use_detections(choose=True)
            return self.track is not None and self.track.seen >= sightings
        if not self.spin_until(seen, timeout):
            raise PickFailed('look', 'no object seen')

    # ------------------------------------------------------------------ driving
    def approach(self, target=None, cfg=None, update=None, timeout=40.0):
        """Drive until target() (position in base_footprint) is at cfg.stop_x. Default: the tracked object."""
        target = target or (lambda: self.object_in_base()[0])
        cfg, update = cfg or self.cfg, update or self.use_detections
        state = {'turning': False, 'last': -1.0}
        self.came_from = self.base_in_odom()[1][:2].copy()

        def step():
            update()
            if self.now_s() - state['last'] < 0.05:
                return False
            state['last'] = self.now_s()
            v, w, state['turning'], done = drive_command(target(), cfg, state['turning'])
            self.send(v, w)
            return done
        try:
            if not self.spin_until(step, timeout):
                raise PickFailed('approach', 'took too long')
        finally:
            for _ in range(3):
                self.send()
                rclpy.spin_once(self, timeout_sec=0.02)
        self.sleep(0.5)
        p = target()
        if not in_reach(p, cfg):
            raise PickFailed('approach', f'stopped with the target at ({p[0]:.3f}, {p[1]:.3f})')

    def back_off(self, timeout=10.0):
        """Reverse along the way the robot just came: that floor was free a moment ago. Then the object or the tray is
        in view again, and there is room to turn."""
        if self.came_from is None or not (self.arm_is_at(self.stowed) or self.arm_is_at(self.carry)):
            return
        R0, t0 = self.base_in_odom()
        distance = min(BACK_OFF, float(np.hypot(*(t0[:2] - self.came_from))))
        self.came_from = None

        def far_enough():
            R, t = self.base_in_odom()
            turned = math.atan2(R[1, 0], R[0, 0]) - math.atan2(R0[1, 0], R0[0, 0])
            self.send(-0.10, -1.5 * math.atan2(math.sin(turned), math.cos(turned)))
            return np.hypot(*(t - t0)[:2]) >= distance - 0.01
        try:
            self.spin_until(far_enough, timeout)
        finally:
            self.send()
        self.sleep(0.3)

    # ------------------------------------------------------------------ arm
    def result(self, client, goal, timeout, stage):
        future = client.send_goal_async(goal)
        if not self.spin_until(future.done, 5.0):
            # Should the answer come later, the arm must not move while the robot thinks that it does not.
            future.add_done_callback(lambda f: f.result().accepted and f.result().cancel_goal_async())
            raise PickFailed(stage, 'no answer to the goal')
        if not future.result().accepted:
            raise PickFailed(stage, 'goal not accepted')
        answer = future.result().get_result_async()
        if not self.spin_until(answer.done, timeout):
            future.result().cancel_goal_async()
            raise PickFailed(stage, 'motion took too long')
        if answer.result().status != 4:
            raise PickFailed(stage, f'motion ended with status {answer.result().status}')

    def move_arm(self, path, stage, seconds=None):
        """path: joint angles, the first is where the arm should be now."""
        steps = np.abs(np.diff(np.array(path), axis=0)).max(axis=1)
        total = seconds or max(1.0, 1.5 * steps.sum() / ARM_SPEED)
        s = np.concatenate([[0.0], np.cumsum(steps)]) / max(steps.sum(), 1e-9)
        # smooth start and stop: s(t) = (1 - cos(pi t)) / 2
        times = np.maximum.accumulate(np.arccos(1 - 2 * np.clip(s, 0, 1)) / math.pi * total)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.ik.names)
        last = 0.0
        for q, t in zip(path[1:], times[1:]):
            if t - last < 0.02:
                t = last + 0.02
            last = t
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(v) for v in q], time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
        self.result(self.arm, goal, total + 6.0, stage)

    def command_gripper(self, angle):
        goal = GripperCommand.Goal()
        goal.command.position, goal.command.max_effort = float(angle), 5.0
        future = self.gripper.send_goal_async(goal)
        if not self.spin_until(future.done, 5.0) or not future.result().accepted:
            raise PickFailed('gripper', 'goal not accepted')

    def close_gripper(self):
        """Close at CLOSE_SPEED. The gripper controller has no speed setting, so the target moves in small steps."""
        smallest, gap, start = self.ik.gripper.gap_range[0], self.gap(), self.now_s()
        while True:
            target = gap - CLOSE_SPEED * (self.now_s() - start)
            if target <= smallest:
                return self.move_gripper(self.ik.gripper.limits[0])
            self.command_gripper(self.ik.gripper.angle_for_gap(target))
            self.sleep(0.05)

    def move_gripper(self, angle, timeout=4.0):
        """Send the goal and wait until the finger stands still; the controller does not always report a stall."""
        self.command_gripper(angle)
        past = [(self.now_s(), self.joints[self.gripper_joint])]

        def still():
            past.append((self.now_s(), self.joints[self.gripper_joint]))
            recent = [p for t, p in past if t > past[-1][0] - 0.4]
            return past[-1][0] - past[0][0] > 0.6 and max(recent) - min(recent) < 0.004
        return self.spin_until(still, timeout)

    def gap(self):
        return self.ik.gripper.gap(self.joints[self.gripper_joint])

    # ------------------------------------------------------------------ the whole thing
    def grasp(self, log):
        """Pick up the tracked object, robot standing still. Ends with the arm in the carrying pose,
        or stowed if the gripper turned out to be empty."""
        p, yaw = self.object_in_base()
        plan = self.planner.plan(p, self.track.size, yaw, self.track.label)
        if not plan.ok:
            raise PickFailed('plan', plan.reason)
        log.update(tilt_deg=round(math.degrees(plan.tilt), 1), grasp_yaw_deg=round(math.degrees(plan.yaw), 1),
                   clearance_mm=round(1e3 * plan.clearance, 1))
        start = np.array([self.joints[n] for n in self.ik.names])
        if np.abs(start - self.stowed).max() > 0.1:
            raise PickFailed('start', 'the arm is not stowed')
        self.way = plan.reach + plan.descend[1:]
        self.move_arm(plan.reach, 'reach')
        self.move_gripper(plan.open_angle)
        self.move_arm(plan.descend, 'descend', DESCEND_S)
        self.close_gripper()
        log['gap_closed_mm'] = round(1e3 * self.gap(), 1)
        self.move_arm(plan.descend[::-1], 'lift', DESCEND_S)
        self.sleep(0.5)
        log['gap_lifted_mm'] = round(1e3 * self.gap(), 1)
        state = grasp_state(1e-3 * log['gap_lifted_mm'], plan.width, plan.open_gap)
        if state != 'held':
            self.move_arm(plan.reach[::-1], 'stow')
            raise PickFailed('grasp', f'gripper {state} after lifting')
        self.way = [self.carry]
        self.move_arm(plan.carry, 'carry')
        log['gap_carried_mm'] = round(1e3 * self.gap(), 1)
        state = grasp_state(1e-3 * log['gap_carried_mm'], plan.width, plan.open_gap)
        if state != 'held':
            raise PickFailed('carry', f'gripper {state} in the carrying pose')
        self.held = (float(self.track.size[0]), 1e-3 * log['gap_carried_mm'], float(self.track.size[2]))

    def arm_is_at(self, pose, tolerance=0.1):
        return np.abs(np.array([self.joints[n] for n in self.ik.names]) - pose).max() < tolerance

    def recover(self):
        """After a failure: go back the way the arm came, and fold it if the gripper is empty."""
        self.abort = False
        self.send()
        now = np.array([self.joints[n] for n in self.ik.names])
        if self.way and not (self.arm_is_at(self.stowed) or self.arm_is_at(self.carry)):
            way = np.array(self.way)
            k = int(np.argmin(np.abs(way - now).max(axis=1)))
            if self.held is None:
                self.move_gripper(self.ik.gripper.angle_for_gap(0.06))
            self.move_arm([now, *way[k::-1]], 'recover')
        if self.arm_is_at(self.carry) and self.held is None:
            self.fold()

    def fold(self):
        now = np.array([self.joints[n] for n in self.ik.names])
        self.move_gripper(self.ik.gripper.angle_for_gap(0.01))
        self.move_arm(joint_path(now, self.stowed), 'stow')

    # ------------------------------------------------------------------ putting it away
    def use_marker(self):
        """Add a new sighting of the tray's marker to the tray track (odom frame)."""
        try:
            tf = self.tf_buffer.lookup_transform('odom', MARKER_FRAME, Time())
        except TransformException:
            return
        stamp = Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
        if stamp == self.tray_stamp or self.now_s() - stamp > 1.0:
            return
        self.tray_stamp = stamp
        R, t = transform_to_Rt(tf)
        pose, base = pose_from_marker(R, t), self.base_in_odom()
        if pose is not None and base is not None:
            self.tray.add(pose, float(np.hypot(*(t - base[1])[:2])))

    def tray_in_base(self):
        R, t = self.base_in_odom()
        x, y, yaw = self.tray.pose
        p = R.T @ (np.array([x, y, 0.0]) - t)
        return np.array([p[0], p[1], yaw - math.atan2(R[1, 0], R[0, 0])])

    def place(self) -> dict:
        """Drive up to the tray, drop the held object into it and fold the arm."""
        log = {'ok': False}
        try:
            if self.held is None or not self.arm_is_at(self.carry):
                raise PickFailed('start', 'no object in the carrying pose')
            self.check_still_held()
            self.tray = TrayTrack()

            def seen():
                self.use_marker()
                return self.tray.seen >= 5
            if not self.spin_until(seen, 6.0):
                raise PickFailed('look', 'the tray marker is not in view')
            self.approach(lambda: self.tray_in_base()[:2], TRAY_APPROACH, self.use_marker)
            tray = self.tray_in_base()
            log['stopped_with_tray_at'] = [round(float(v), 4) for v in tray]
            plan = plan_place(self.planner, tray, self.held)
            if not plan.ok:
                raise PickFailed('plan', plan.reason)
            log['clearance_mm'] = round(1e3 * plan.clearance, 1)
            self.check_still_held()
            self.way = plan.path
            self.move_arm(plan.path, 'reach')
            self.check_still_held()
            self.move_gripper(plan.open_angle)
            self.held = None
            self.sleep(0.5)
            self.move_arm(plan.path[::-1], 'back')
            self.fold()
            self.back_off()
            log['ok'] = True
        except PickFailed as e:
            log.update(failed_at=e.stage, why=e.why)
            self.try_recover(log)
        return log

    def check_still_held(self):
        if grasp_state(self.gap(), self.held[1]) != 'held':
            self.held = None
            raise PickFailed('lost', 'the object is no longer in the gripper')

    def try_recover(self, log):
        try:
            self.recover()
            self.back_off()
        except PickFailed as e:
            log['recovery'] = str(e)

    def pick(self, expected=None) -> dict:
        """expected: (x, y) of the wanted object in the odom frame; None = the nearest one."""
        log, self.held, self.way, self.expected = {'ok': False}, None, [], expected
        try:
            self.look()
            log['seen_at_m'] = [round(float(v), 3) for v in self.object_in_base()[0][:2]]
            self.approach()
            p, _ = self.object_in_base()
            log.update(label=self.track.label, sightings=self.sightings,
                       size_mm=[round(1e3 * float(v), 1) for v in self.track.size],
                       stopped_with_object_at_m=[round(float(v), 4) for v in p[:2]])
            self.grasp(log)
            self.back_off()
            log['ok'] = True
        except PickFailed as e:
            log.update(failed_at=e.stage, why=e.why)
            self.try_recover(log)
        return log


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--real', action='store_true', help='real robot: wall clock instead of simulation time')
    ap.add_argument('--camera-pitch', type=float, help='rad; empty = robot_spec.yaml')
    args = ap.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = Picker(sim=not args.real, camera_pitch=args.camera_pitch)
    try:
        node.wait_ready()
        log = node.pick()
        print(json.dumps(log, indent=1))
    except KeyboardInterrupt:
        node.send()
        log = {'ok': False}
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if log['ok'] else 1)


if __name__ == '__main__':
    main()

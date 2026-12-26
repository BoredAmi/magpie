"""manipulation_server: pick and place as ROS 2 actions, plus the tray's place on the map.

Actions:    /pick_object, /place_object (jgb_rover_interfaces); one at a time
Publishes:  /tray/pose (geometry_msgs/PoseStamped in the map frame, latched)

The picking code blocks while it works, so it runs in the main thread and the action servers in a second one.
"""
import json
import queue
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from jgb_rover_interfaces.action import PickObject, PlaceObject
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import TransformException

from jgb_rover_objects.ros_tools import transform_to_Rt, yaw_pose
from jgb_rover_tasks.pick_object import PickFailed, Picker
from jgb_rover_tasks.tray_core import MARKER_FRAME, TrayTrack, pose_from_marker


class Job:
    def __init__(self, handle):
        self.handle, self.log, self.done = handle, None, threading.Event()


class ManipulationServer(Node):
    def __init__(self):
        super().__init__('manipulation_server')
        sim = self.get_parameter('use_sim_time').value
        pitch = self.declare_parameter('camera_pitch', '').value
        self.picker = Picker(sim=sim, camera_pitch=pitch or None)
        self.jobs, self.busy = queue.Queue(), threading.Lock()
        group = ReentrantCallbackGroup()
        for kind, name in ((PickObject, 'pick_object'), (PlaceObject, 'place_object')):
            ActionServer(self, kind, name, lambda handle, k=kind: self.execute(handle, k), callback_group=group,
                         goal_callback=self.on_goal, cancel_callback=self.on_cancel)

    def on_goal(self, _):
        return GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT

    def on_cancel(self, _):
        self.picker.abort = True
        return CancelResponse.ACCEPT

    def execute(self, handle, kind):
        result = kind.Result()
        with self.busy:
            job = Job(handle)
            self.jobs.put(job)
            job.done.wait()
        log = job.log
        result.success, result.failed_at = log['ok'], log.get('failed_at', '')
        result.message, result.holding = json.dumps(log), self.picker.held is not None
        if log['ok']:
            handle.succeed()
        elif handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return result


def run(job, picker):
    goal = job.handle.request
    if isinstance(goal, PlaceObject.Goal):
        return picker.place()
    try:
        frame = goal.expected.header.frame_id
        R, t = transform_to_Rt(picker.tf_buffer.lookup_transform('odom', frame, Time()))
    except TransformException as e:
        return {'ok': False, 'failed_at': 'start', 'why': str(e)}
    p = goal.expected.point
    return picker.pick((R @ np.array([p.x, p.y, p.z]) + t)[:2])


def main():
    rclpy.init()
    server = ManipulationServer()
    picker = server.picker
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(server)
    threading.Thread(target=executor.spin, daemon=True).start()

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tray_pub, tray, last = picker.create_publisher(PoseStamped, '/tray/pose', latched), TrayTrack(), [None]

    def watch_tray():
        """Runs also during a job, because the picker spins its own node."""
        try:
            tf = picker.tf_buffer.lookup_transform('map', MARKER_FRAME, Time())
            base = picker.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return
        if tf.header.stamp == last[0]:
            return
        last[0] = tf.header.stamp
        R, t = transform_to_Rt(tf)
        pose, distance = pose_from_marker(R, t), float(np.hypot(*(t - transform_to_Rt(base)[1])[:2]))
        if pose is None or distance > 2.0:
            return
        tray.add(pose, distance)
        if tray.seen >= 5:
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = tf.header.stamp, 'map'
            msg.pose = yaw_pose((*tray.pose[:2], 0.0), tray.pose[2])
            tray_pub.publish(msg)
    picker.create_timer(0.1, watch_tray)
    try:
        picker.wait_ready()
        picker.get_logger().info('ready to pick and place')
        while rclpy.ok():
            rclpy.spin_once(picker, timeout_sec=0.05)
            try:
                job = server.jobs.get_nowait()
            except queue.Empty:
                continue
            picker.abort = False
            try:
                job.log = run(job, picker)
            except Exception as e:                       # answer the caller whatever happens, then stop
                job.log = {'ok': False, 'failed_at': 'error', 'why': repr(e)}
                raise
            finally:
                picker.get_logger().info(json.dumps(job.log or {}))
                job.done.set()
    except PickFailed as e:
        picker.get_logger().fatal(str(e))
        raise SystemExit(1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():                                   # Ctrl-C makes every ROS call fail; that is fine
            raise
    finally:
        if rclpy.ok():
            picker.send()                                # wheels off
        executor.shutdown(timeout_sec=1.0)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

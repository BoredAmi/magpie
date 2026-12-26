"""Talk to a running Gazebo Fortress world: add, move and remove models, read their true poses.

Uses the `ign` command line tool, because Fortress has no Python bindings and ros_gz_bridge (Humble) does not
bridge these services. IGN_PARTITION must be the one the simulation was started with.
"""
import json
import os
import re
import subprocess
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from jgb_rover_objects.camera_core import depth_to_metres, quat_to_matrix
from jgb_rover_objects.objects_core import ObjectPose, model_sdf, object_name, parse_name
from jgb_rover_objects.ros_tools import camera_from, pose_to_Rt, stamp_s, transform_to_Rt

ROBOT = 'arm_rover'


def world_file(world: str) -> str:
    return world if world.endswith('.sdf') else os.path.join(
        get_package_share_directory('jgb_rover_gazebo'), 'worlds', f'{world}.sdf')


def models_dir() -> str:
    return os.path.join(get_package_share_directory('jgb_rover_objects'), 'models')


class Gazebo:
    def __init__(self, world='apartment'):
        self.world = os.path.splitext(os.path.basename(world))[0]

    def call(self, service, reqtype, request, tries=1):
        """tries > 1 only for requests that may safely be repeated: a busy computer answers late."""
        for _ in range(tries):
            out = subprocess.run(['ign', 'service', '-s', f'/world/{self.world}/{service}', '--reqtype',
                                  f'ignition.msgs.{reqtype}', '--reptype', 'ignition.msgs.Boolean',
                                  '--timeout', '10000', '--req', request], capture_output=True, text=True, timeout=30)
            if 'data: true' in out.stdout:
                return
        raise RuntimeError(f'{service} failed: {out.stdout.strip()} {out.stderr.strip()} '
                           '(is the simulation running with the same IGN_PARTITION?)')

    def poses(self) -> dict:
        """{model name: (R, t)} of everything in the world."""
        out = subprocess.run(['ign', 'topic', '-e', '-n', '1', '--json-output', '-t',
                              f'/world/{self.world}/pose/info'], capture_output=True, text=True, timeout=30)
        result = {}
        if not out.stdout.strip():
            raise RuntimeError(f'no poses from the world {self.world}: is it running with the same IGN_PARTITION?')
        message = json.JSONDecoder().raw_decode(out.stdout.strip())[0]           # sometimes more than one arrives
        for p in message.get('pose', []):
            q, t = p.get('orientation', {}), p.get('position', {})
            if q:
                result[p['name']] = (quat_to_matrix(*(q.get(k, 0.0) for k in 'xyzw')),
                                     np.array([t.get(k, 0.0) for k in 'xyz'], float))
        return result

    def objects(self) -> list:
        """The spawned small objects with their true poses."""
        out = []
        for name, (R, t) in self.poses().items():
            known = parse_name(name)
            if known:
                out.append(ObjectPose(known[0], known[1], t, R, name))
        return sorted(out, key=lambda o: int(re.match(r'obj_(\d+)', o.name).group(1)))

    def spawn(self, items) -> list:
        """items: (class, colour, x, y, yaw). Returns the model names."""
        used = [int(re.match(r'obj_(\d+)', o.name).group(1)) for o in self.objects()]
        first, names, req = max(used, default=0) + 1, [], ''
        for i, (cls, colour, x, y, yaw) in enumerate(items):
            name = object_name(first + i, cls, colour)
            z = parse_name(name)[0].size[2] / 2 + 0.001
            sdf = model_sdf(models_dir(), cls, colour, name).replace('\\', '\\\\').replace('"', '\\"')
            sdf = sdf.replace('\n', ' ')
            req += (f'data {{ sdf: "{sdf}" name: "{name}" pose {{ position {{ x: {x} y: {y} z: {z} }} '
                    f'orientation {{ z: {np.sin(yaw / 2)} w: {np.cos(yaw / 2)} }} }} }} ')
            names.append(name)
        try:
            self.call('create_multiple', 'EntityFactory_V', req)
        except RuntimeError:                                       # a busy computer may answer too late
            if not set(names) <= {o.name for o in self.objects()}:
                raise
        return names

    def remove(self, name: str):
        self.call('remove', 'Entity', f'name: "{name}" type: MODEL')

    def clear(self) -> int:
        """Remove all small objects; asks again if an answer got lost."""
        removed = set()
        for _ in range(4):
            names = [o.name for o in self.objects()]
            if not names:
                return len(removed)
            for n in names:
                try:
                    self.remove(n)
                except RuntimeError:
                    pass
                removed.add(n)
            time.sleep(0.5)
        raise RuntimeError(f'could not remove {names}')

    def move(self, name, x, y, yaw, z=0.0):
        self.call('set_pose', 'Pose', f'name: "{name}" position {{ x: {x} y: {y} z: {z} }} '
                  f'orientation {{ z: {np.sin(yaw / 2)} w: {np.cos(yaw / 2)} }}', tries=3)


class SimCamera(Node):
    """Latest pictures and the true robot pose, in simulation time."""

    def __init__(self, name):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest = {}
        self.odom = []
        for key, typ, topic in (('depth', Image, '/camera/depth/image_rect_raw'),
                                ('colour', Image, '/camera/color/image_raw'),
                                ('info', CameraInfo, '/camera/depth/camera_info')):
            self.create_subscription(typ, topic, lambda m, k=key: self.latest.__setitem__(k, m),
                                     qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ground_truth/odom', self._odom_cb, 50)

    def _odom_cb(self, msg):
        self.odom = self.odom[-300:] + [msg]

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, condition, timeout=60.0):
        end = time.monotonic() + timeout                           # wall clock: the simulation may be slow
        while rclpy.ok() and not condition():
            if time.monotonic() > end:
                raise TimeoutError('no data from the simulation')
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, seconds):
        self.spin_until(lambda: self.now_s() > 0)
        end = self.now_s() + seconds
        self.spin_until(lambda: self.now_s() >= end)

    def robot_pose(self, stamp: float):
        """True (R, t) of base_footprint in the world, from the sample closest to the stamp."""
        self.spin_until(lambda: self.odom and stamp_s(self.odom[-1].header.stamp) >= stamp)
        msg = min(self.odom, key=lambda m: abs(stamp_s(m.header.stamp) - stamp))
        return pose_to_Rt(msg.pose.pose)

    def base_camera(self):
        """Camera with its pose in base_footprint."""
        ready = lambda: 'info' in self.latest and self.tf_buffer.can_transform(   # noqa: E731
            'base_footprint', 'camera_depth_optical_frame', Time())
        self.spin_until(ready)
        tf = self.tf_buffer.lookup_transform('base_footprint', 'camera_depth_optical_frame', Time())
        return camera_from(self.latest['info'], *transform_to_Rt(tf))

    def picture(self, after: float):
        """(stamp, depth [m], colour BGR), both taken at the same moment after the given time."""
        def ready():
            d, c = self.latest.get('depth'), self.latest.get('colour')
            return (d is not None and c is not None and d.header.stamp == c.header.stamp
                    and stamp_s(d.header.stamp) > after)
        self.spin_until(ready)
        d, c = self.latest['depth'], self.latest['colour']
        return (stamp_s(d.header.stamp), depth_to_metres(self.bridge.imgmsg_to_cv2(d, 'passthrough')),
                self.bridge.imgmsg_to_cv2(c, 'bgr8'))

"""object_memory: remembers the detected objects in the map frame.

Subscribes: /objects/detections, depth_topic + camera_info_topic (to know what should have been visible), TF
Publishes:  /objects/map (vision_msgs/Detection3DArray in map_frame, id = object number, confirmed objects only)
            /objects/markers (visualization_msgs/MarkerArray, faint while not confirmed yet)
Service:    /objects/clear (std_srvs/Trigger) forgets everything
"""
from collections import deque

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray
from visualization_msgs.msg import Marker, MarkerArray

from jgb_rover_objects.camera_core import depth_to_metres
from jgb_rover_objects.memory_core import MemoryConfig, ObjectMemory
from jgb_rover_objects.ros_tools import camera_from, from_msg, moved, stamp_s, to_msg, transform_to_Rt, yaw_pose


class ObjectMemoryNode(Node):
    def __init__(self):
        super().__init__('object_memory')
        p = lambda name, default: self.declare_parameter(name, default).value   # noqa: E731
        depth_topic = p('depth_topic', '/camera/depth/image_rect_raw')
        info_topic = p('camera_info_topic', '/camera/depth/camera_info')
        self.map_frame = p('map_frame', 'map')
        self.base_frame = p('base_frame', 'base_footprint')
        cfg = MemoryConfig()
        for key, default in vars(cfg).items():
            setattr(cfg, key, p(key, default))
        self.memory = ObjectMemory(cfg)

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.info = None
        self.depths = deque(maxlen=30)
        self.waiting = deque(maxlen=20)                            # detections whose TF has not arrived yet
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Detection3DArray, '/objects/map', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/objects/markers', latched)
        self.create_subscription(CameraInfo, info_topic, self.info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, depth_topic, self.depths.append, qos_profile_sensor_data)
        self.create_subscription(Detection3DArray, '/objects/detections', self.waiting.append, 10)
        self.create_service(Trigger, '/objects/clear', self.clear)
        self.create_timer(0.05, self.work)

    def info_cb(self, msg):
        if msg.k[0] > 0:
            self.info = msg

    def clear(self, _, response):
        self.memory = ObjectMemory(self.memory.cfg)
        response.success = True
        return response

    def work(self):
        """The map frame lags behind the pictures, so detections wait here until their transform is known. One that
        is older than the first transform would wait forever: it is skipped as soon as a newer one is ready."""
        while self.waiting:
            ready = next((i for i, m in enumerate(self.waiting) if self.tf_buffer.can_transform(
                self.map_frame, m.header.frame_id, Time.from_msg(m.header.stamp))), None)
            if ready is None:
                if len(self.waiting) == self.waiting.maxlen:
                    self.get_logger().warn(f'waiting for TF {self.map_frame}', throttle_duration_sec=5.0)
                return
            for _ in range(ready):
                self.waiting.popleft()
            msg = self.waiting.popleft()
            self.process(msg, Time.from_msg(msg.header.stamp))

    def process(self, msg, stamp):
        try:
            R, t = transform_to_Rt(self.tf_buffer.lookup_transform(self.map_frame, msg.header.frame_id, stamp))
            image = next((d for d in self.depths if d.header.stamp == msg.header.stamp), None)
            camera = depth = None
            if image is not None and self.info is not None:
                cam_tf = self.tf_buffer.lookup_transform(self.base_frame, image.header.frame_id, Time())
                camera = camera_from(self.info, *transform_to_Rt(cam_tf)).moved(R, t)
                depth = depth_to_metres(self.bridge.imgmsg_to_cv2(image, 'passthrough'))
        except TransformException as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        self.memory.update([moved(from_msg(d), R, t) for d in msg.detections], stamp_s(msg.header.stamp),
                           camera, depth)
        self.publish(msg.header.stamp)

    def publish(self, stamp):
        out = Detection3DArray()
        out.header.stamp, out.header.frame_id = stamp, self.map_frame
        confirmed = {t.id for t in self.memory.confirmed()}
        markers = [Marker(action=Marker.DELETEALL)]
        for t in self.memory.tracks:
            sure = t.id in confirmed
            if sure:
                out.detections.append(to_msg(out.header, t.x, t.size, t.yaw, t.label, t.probability, t.P,
                                             0.1, str(t.id)))
            box = Marker(header=out.header, ns='objects', id=t.id, type=Marker.CUBE, pose=yaw_pose(t.x, t.yaw))
            box.scale.x, box.scale.y, box.scale.z = (float(max(s, 0.005)) for s in t.size)
            box.color.r, box.color.g, box.color.b, box.color.a = 0.1, 0.8, 0.3, (0.9 if sure else 0.25)
            markers.append(box)
            if sure:
                text = Marker(header=out.header, ns='labels', id=t.id, type=Marker.TEXT_VIEW_FACING,
                              pose=yaw_pose(t.x + np.array([0, 0, 0.08]), 0.0), text=f'{t.id} {t.label}')
                text.scale.z = 0.05
                text.color.r = text.color.g = text.color.b = 0.1
                text.color.a = 1.0
                markers.append(text)
        self.pub.publish(out)
        self.marker_pub.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = ObjectMemoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

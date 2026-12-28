"""object_detector: depth + colour image -> small objects on the floor, in base_footprint.

Subscribes: depth_topic (16UC1 mm or 32FC1 m) and colour_topic, aligned pixel by pixel, camera_info_topic, TF
Publishes:  /objects/detections (vision_msgs/Detection3DArray, base_frame; also when nothing was found)
            /objects/debug_image (sensor_msgs/Image, only while somebody listens)

On the robot use the aligned depth of realsense2_camera (align_depth.enable:=true):
/camera/aligned_depth_to_color/image_raw with /camera/color/camera_info. In simulation both cameras are the same
by construction. The parameter `segmenter` chooses the method: depth_cluster (segment_core.py, shapes only) or
learned (learned_core.py, colour picture, class names).
"""
import time

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray

from jgb_rover_objects.camera_core import depth_to_metres
from jgb_rover_objects.learned_core import LearnedConfig, LearnedSegmenter
from jgb_rover_objects.localise_core import localise
from jgb_rover_objects.ros_tools import camera_from, stamp_s, to_msg, transform_to_Rt
from jgb_rover_objects.segment_core import DepthClusterConfig, DepthClusterSegmenter, Frame


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector')
        p = lambda name, default: self.declare_parameter(name, default).value   # noqa: E731
        depth_topic = p('depth_topic', '/camera/depth/image_rect_raw')
        colour_topic = p('colour_topic', '/camera/color/image_raw')
        info_topic = p('camera_info_topic', '/camera/depth/camera_info')
        self.base_frame = p('base_frame', 'base_footprint')
        self.max_rate = p('max_rate', 5.0)                         # Hz, pictures above this are dropped
        self.min_score = p('min_score', 0.2)
        self.refit_floor = p('refit_floor', True)
        name = p('segmenter', 'depth_cluster')
        configs = {'depth_cluster': DepthClusterConfig(), 'learned': LearnedConfig()}
        for method, cfg in configs.items():
            for key, default in vars(cfg).items():
                setattr(cfg, key, p(f'{method}.{key}', default))
        self.depth_noise = configs['depth_cluster'].depth_noise
        self.segmenter = {'depth_cluster': DepthClusterSegmenter, 'learned': LearnedSegmenter}[name](configs[name])

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.info = None
        self.camera, self.camera_key = None, None
        self.last = 0.0
        self.ms = []
        self.pub = self.create_publisher(Detection3DArray, '/objects/detections', 10)
        self.debug_pub = self.create_publisher(Image, '/objects/debug_image', 1)
        self.create_subscription(CameraInfo, info_topic, self.info_cb, qos_profile_sensor_data)
        subs = [message_filters.Subscriber(self, Image, t, qos_profile=qos_profile_sensor_data)
                for t in (depth_topic, colour_topic)]
        self.sync = message_filters.ApproximateTimeSynchronizer(subs, 5, 0.05)
        self.sync.registerCallback(self.image_cb)
        self.create_timer(10.0, self.report)

    def info_cb(self, msg):
        if self.info is not None and stamp_s(msg.header.stamp) < stamp_s(self.info.header.stamp) - 1.0:
            for queue in self.sync.queues:                         # the simulation was restarted
                queue.clear()
        if msg.k[0] > 0:
            self.info = msg

    def update_camera(self, header) -> bool:
        if self.info is None:
            self.get_logger().warn('waiting for camera_info', throttle_duration_sec=5.0)
            return False
        try:
            R, t = transform_to_Rt(self.tf_buffer.lookup_transform(self.base_frame, header.frame_id, Time()))
        except TransformException as e:
            self.get_logger().warn(f'waiting for TF: {e}', throttle_duration_sec=5.0)
            return False
        key = (np.round(R, 5).tobytes(), np.round(t, 4).tobytes(), tuple(self.info.k), self.info.width)
        if key != self.camera_key:                                 # keeps the ray table of a fixed camera
            self.camera, self.camera_key = camera_from(self.info, R, t), key
        return True

    def image_cb(self, depth_msg, colour_msg):
        now = time.monotonic()
        if now - self.last < 1.0 / self.max_rate or not self.update_camera(depth_msg.header):
            return
        self.last = now
        t0 = time.perf_counter()
        depth = depth_to_metres(self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough'))
        colour = self.bridge.imgmsg_to_cv2(colour_msg, 'bgr8')
        if colour.shape[:2] != depth.shape or depth.shape != (self.camera.height, self.camera.width):
            self.get_logger().error('depth, colour and camera_info differ in size: use the aligned depth topic',
                                    throttle_duration_sec=5.0)
            return
        frame = Frame(depth, self.camera, colour, self.refit_floor)
        out = Detection3DArray()
        out.header.stamp, out.header.frame_id = depth_msg.header.stamp, self.base_frame
        drawn = []
        for inst in self.segmenter.segment(frame):
            d = localise(frame, inst, self.depth_noise) if inst.score >= self.min_score else None
            if d is not None:
                out.detections.append(to_msg(out.header, d.position, d.size, d.yaw, d.label, d.score,
                                             d.covariance, d.yaw_std))
                drawn.append((inst, d))
        self.pub.publish(out)
        self.ms.append(1e3 * (time.perf_counter() - t0))
        if self.debug_pub.get_subscription_count():
            self.publish_debug(colour.copy(), drawn, colour_msg.header)

    def publish_debug(self, img, drawn, header):
        for inst, d in drawn:
            img[inst.mask] = (0.5 * img[inst.mask] + (0, 127, 127)).astype(np.uint8)
            r, c = np.nonzero(inst.mask)
            text = f'{d.label[:5]} {d.position[0]:.2f},{d.position[1]:+.2f} h{100 * d.size[2]:.0f} {d.score:.2f}'
            cv2.putText(img, text, (int(c.min()), int(r.min()) - 4), cv2.FONT_HERSHEY_PLAIN, 0.8, (0, 0, 200))
        msg = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        msg.header = header
        self.debug_pub.publish(msg)

    def report(self):
        if self.ms:
            self.get_logger().info(f'{len(self.ms)} pictures, processing {np.mean(self.ms):.0f} ms mean / '
                                   f'{np.percentile(self.ms, 95):.0f} ms p95')
            self.ms = []


def main():
    rclpy.init()
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

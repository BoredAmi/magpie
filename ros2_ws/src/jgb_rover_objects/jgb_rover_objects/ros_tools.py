"""Conversions between ROS messages and the core classes, shared by the nodes and scripts."""
import numpy as np
from geometry_msgs.msg import Pose
from vision_msgs.msg import Detection3D, ObjectHypothesisWithPose

from jgb_rover_objects.camera_core import Camera, quat_to_matrix
from jgb_rover_objects.localise_core import Detection


def stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def transform_to_Rt(tf):
    """TransformStamped -> R, t"""
    q, t = tf.transform.rotation, tf.transform.translation
    return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])


def pose_to_Rt(pose):
    q, t = pose.orientation, pose.position
    return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])


def camera_from(info, R, t) -> Camera:
    return Camera(np.array(info.k, float).reshape(3, 3), info.width, info.height, R, t)


def yaw_pose(position, yaw) -> Pose:
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in position)
    p.orientation.z, p.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
    return p


def to_msg(header, position, size, yaw, label, score, covariance, yaw_std, object_id='') -> Detection3D:
    msg = Detection3D(header=header, id=object_id)
    msg.bbox.center = yaw_pose(position, yaw)
    msg.bbox.size.x, msg.bbox.size.y, msg.bbox.size.z = (float(v) for v in size)
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id, hyp.hypothesis.score = label, float(score)
    hyp.pose.pose = msg.bbox.center
    cov = np.zeros((6, 6))
    cov[:3, :3] = covariance
    cov[3, 3] = cov[4, 4] = 1e-6
    cov[5, 5] = yaw_std ** 2
    hyp.pose.covariance = cov.ravel().tolist()
    msg.results.append(hyp)
    return msg


def from_msg(msg: Detection3D) -> Detection:
    hyp, q, p, s = msg.results[0], msg.bbox.center.orientation, msg.bbox.center.position, msg.bbox.size
    cov = np.array(hyp.pose.covariance).reshape(6, 6)
    return Detection(np.array([p.x, p.y, p.z]), np.array([s.x, s.y, s.z]), float(2 * np.arctan2(q.z, q.w)),
                     hyp.hypothesis.class_id, hyp.hypothesis.score, cov[:3, :3], float(np.sqrt(cov[5, 5])))


def moved(d: Detection, R, t) -> Detection:
    """The detection in another frame that differs by a rigid transform (rotation about z for the yaw)."""
    yaw = np.arctan2(R[1, 0], R[0, 0])
    return Detection(R @ d.position + t, d.size, d.yaw + yaw, d.label, d.score, R @ d.covariance @ R.T,
                     d.yaw_std, d.pixels)

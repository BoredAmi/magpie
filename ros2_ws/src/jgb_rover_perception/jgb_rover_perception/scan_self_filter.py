"""/scan_raw (lidar driver or Gazebo) -> /scan without the hits on the robot itself.

Lidar pose, filter box and topics come from robot_spec.yaml; parameter 'model' picks lidar.models.*.
"""
import array

import rclpy
from jgb_rover_control.spec_params import load_spec
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .self_filter_core import filter_self_hits


class ScanSelfFilter(Node):
    def __init__(self):
        super().__init__('scan_self_filter')
        lidar = load_spec()['lidar']
        model = self.declare_parameter('model', 'rplidar_c1').value
        x, y = lidar['seat']['lidar_centre_xy']
        self.pose = (x, y, lidar['models'][model]['yaw'])
        self.box = lidar['self_filter_box']
        self.pub = self.create_publisher(LaserScan, lidar['topic'], 10)
        self.create_subscription(LaserScan, lidar['raw_topic'], self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        r = filter_self_hits(msg.ranges, msg.angle_min, msg.angle_increment, self.pose, self.box)
        msg.ranges = array.array('f', r.tobytes())
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanSelfFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

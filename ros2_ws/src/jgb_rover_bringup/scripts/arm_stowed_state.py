#!/usr/bin/env python3
"""Real robot, no arm driver yet: publish the SO-101 joints at robot_spec arm_so101.poses.stowed on
/joint_states (arm joints only; the wheels come from joint_state_broadcaster), so TF has the arm
links and RViz / the planning scene show it. Replace with the real arm interface later
(docs/arm_real_options.md). Do not run it while something else drives the arm joints.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from jgb_rover_bringup.drive_tools import load_spec


class ArmStowedState(Node):
    def __init__(self):
        super().__init__('arm_stowed_state')
        prefix = self.declare_parameter('prefix', 'arm_').value
        pose = self.declare_parameter('pose', 'stowed').value
        rate = self.declare_parameter('rate_hz', 10.0).value
        target = load_spec()['arm_so101']['poses'][pose]
        self.names = [prefix + j for j in target]
        self.positions = [float(v) for v in target.values()]
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().warn(f'no arm driver: publishing the arm at "{pose}" (not measured)')

    def tick(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name, msg.position = self.names, self.positions
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ArmStowedState()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

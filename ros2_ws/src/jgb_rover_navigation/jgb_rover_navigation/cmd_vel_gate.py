"""cmd_vel_gate: Nav2's Twist -> the base's TwistStamped, and only while the arm is stowed or carrying.

Subscribes: cmd_vel_smoothed (Twist), /joint_states
Publishes:  /cmd_vel (TwistStamped)

The robot must not drive with the arm reaching out: it would hit things no scan checks for. With the arm away
from arm_so101.poses.stowed and .carry (robot_spec.yaml), or with no recent joint states, every command becomes zero.
"""
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from jgb_rover_control.spec_params import load_spec
from rclpy.node import Node
from sensor_msgs.msg import JointState


def is_stowed(positions: dict, stowed: dict, tolerance: float) -> bool:
    """All arm joints of the stowed pose known and within tolerance [rad]. The gripper may hold something."""
    return all(name in positions and abs(positions[name] - value) <= tolerance for name, value in stowed.items())


class CmdVelGate(Node):
    def __init__(self):
        super().__init__('cmd_vel_gate')
        self.require_stowed = self.declare_parameter('require_stowed', True).value
        self.tolerance = self.declare_parameter('stowed_tolerance', 0.10).value      # rad
        self.max_age = self.declare_parameter('joint_states_timeout', 0.5).value     # s
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        poses = load_spec()['arm_so101']['poses']
        self.allowed = [{f'arm_{j}': v for j, v in poses[p].items() if j != 'gripper'} for p in ('stowed', 'carry')]
        self.positions, self.seen = {}, None
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(JointState, '/joint_states', self.joints_cb, 20)
        self.create_subscription(Twist, 'cmd_vel_smoothed', self.cmd_cb, 10)

    def joints_cb(self, msg):
        arm = {n: p for n, p in zip(msg.name, msg.position) if n in self.allowed[0]}
        if arm:                                            # wheels and arm can come in separate messages
            self.positions.update(arm)
            self.seen = self.get_clock().now()

    def may_drive(self) -> bool:
        if not self.require_stowed:
            return True
        if self.seen is None or (self.get_clock().now() - self.seen).nanoseconds * 1e-9 > self.max_age:
            return False
        return any(is_stowed(self.positions, pose, self.tolerance) for pose in self.allowed)

    def cmd_cb(self, msg):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.base_frame
        if self.may_drive():
            out.twist = msg
        elif msg.linear.x or msg.angular.z:
            self.get_logger().warn('arm neither stowed nor in the carrying pose (or no joint states): not driving', throttle_duration_sec=2.0)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = CmdVelGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

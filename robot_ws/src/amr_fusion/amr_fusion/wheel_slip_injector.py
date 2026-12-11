"""wheel_slip_injector: makes wheel odometry lie the way it does on a real robot.

Gazebo's DiffDrive odometry is computed from wheel joint speeds on a perfect floor, so it
barely drifts. Real wheels slip on dust, ramps, cable covers and carpet edges. When they
slip, the encoders count rotation the robot never travelled, and one-sided slip shows up
as a fake yaw rate. That fake yaw is what skews maps.

This node sits between Gazebo and the EKF:

    /wheel/odom_raw  (gz DiffDrive twist)  -->  [SlipModel]  -->  /wheel/odom  (+ covariance)
                                                             -->  /wheel/slip_active (Bool)

The model lives in slip_model.py (ROS-free, unit-tested). Runs are repeatable via `seed`.
The EKF fuses only the twist; the integrated pose is published for comparison/plots.
"""
import math

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool

from amr_fusion.slip_model import SlipConfig, SlipModel


def yaw_to_quat(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def diag6(d):
    cov = [0.0] * 36
    for i, v in enumerate(d):
        cov[i * 7] = float(v)
    return cov


class WheelSlipInjector(Node):

    def __init__(self):
        super().__init__('wheel_slip_injector')
        d = SlipConfig()
        self.declare_parameter('enabled', d.enabled)
        self.declare_parameter('seed', d.seed)
        self.declare_parameter('slip_period_s', d.period_s)
        self.declare_parameter('slip_duration_s', d.duration_s)
        self.declare_parameter('slip_gain', d.gain)
        self.declare_parameter('yaw_slip_bias', d.yaw_bias)
        self.declare_parameter('vx_noise_std', d.vx_noise_std)
        self.declare_parameter('wz_noise_std', d.wz_noise_std)
        # Covariances we ADVERTISE to the EKF. Constant on purpose: a real wheel-odometry
        # driver has no idea when it is slipping.
        self.declare_parameter('twist_cov_diag', [0.01, 0.001, 1e6, 1e6, 1e6, 0.02])
        self.declare_parameter('pose_cov_diag', [0.05, 0.05, 1e6, 1e6, 1e6, 0.1])

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = SlipConfig(enabled=g('enabled'), seed=g('seed'), period_s=g('slip_period_s'),
                              duration_s=g('slip_duration_s'), gain=g('slip_gain'),
                              yaw_bias=g('yaw_slip_bias'), vx_noise_std=g('vx_noise_std'),
                              wz_noise_std=g('wz_noise_std'))
        self.model = SlipModel(self.cfg)
        self.twist_cov = diag6(g('twist_cov_diag'))
        self.pose_cov = diag6(g('pose_cov_diag'))

        self.pub = self.create_publisher(Odometry, '/wheel/odom', 20)
        self.slip_pub = self.create_publisher(Bool, '/wheel/slip_active', 10)
        self.create_subscription(Odometry, '/wheel/odom_raw', self._on_odom, 20)
        c = self.cfg
        self.get_logger().info(
            f'slip injection {"ON" if c.enabled else "OFF (noise only)"}: {c.duration_s}s every '
            f'{c.period_s}s, gain {c.gain}, yaw bias {c.yaw_bias} rad/s, seed {c.seed}')

    def _on_odom(self, msg: Odometry):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        vx, wz, slipping = self.model.step(t, msg.twist.twist.linear.x, msg.twist.twist.angular.z)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = self.model.x
        out.pose.pose.position.y = self.model.y
        out.pose.pose.orientation = yaw_to_quat(self.model.yaw)
        out.pose.covariance = self.pose_cov
        out.twist.twist.linear.x = vx
        out.twist.twist.angular.z = wz
        out.twist.covariance = self.twist_cov
        self.pub.publish(out)
        self.slip_pub.publish(Bool(data=slipping))


def main(args=None):
    rclpy.init(args=args)
    node = WheelSlipInjector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

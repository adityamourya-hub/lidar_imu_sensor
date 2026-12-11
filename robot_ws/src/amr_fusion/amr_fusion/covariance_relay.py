"""covariance_relay: republish Odometry or Imu with covariances we choose.

Why this exists
---------------
An EKF weights each measurement by its covariance (R). If a driver publishes all zeros,
robot_localization clamps them to a tiny epsilon and trusts that sensor almost completely.
Scan-matching odometry and simulated IMUs often publish zeros or fixed placeholders. Making R
an explicit, version-controlled parameter is what makes the filter tunable at all.

    ros2 run amr_fusion covariance_relay --ros-args -p msg_type:=odom \
        -r in:=/scan_odom_raw -r out:=/scan_odom -p pose_cov_diag:="[0.01,0.01,1e6,1e6,1e6,0.02]"
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def diag(values, n):
    out = [0.0] * (n * n)
    for i, v in enumerate(values):
        out[i * (n + 1)] = float(v)
    return out


def is_all_zero(cov) -> bool:
    return all(abs(c) < 1e-12 for c in cov)


class CovarianceRelay(Node):

    def __init__(self):
        super().__init__('covariance_relay')
        self.declare_parameter('msg_type', 'odom')          # 'odom' or 'imu'
        self.declare_parameter('only_if_zero', False)       # keep the driver's values when present
        # Odometry: 6x6 (x, y, z, roll, pitch, yaw). 1e6 = "do not use this axis".
        self.declare_parameter('pose_cov_diag', [0.01, 0.01, 1e6, 1e6, 1e6, 0.02])
        self.declare_parameter('twist_cov_diag', [0.02, 0.02, 1e6, 1e6, 1e6, 0.04])
        # Imu: 3x3 each
        self.declare_parameter('orientation_cov_diag', [0.01, 0.01, 0.05])
        self.declare_parameter('angular_velocity_cov_diag', [4e-4, 4e-4, 4e-4])      # sigma 0.02 rad/s
        self.declare_parameter('linear_acceleration_cov_diag', [4e-3, 4e-3, 4e-3])   # sigma 0.06 m/s^2

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.only_if_zero = g('only_if_zero')
        kind = g('msg_type')

        if kind == 'odom':
            self.pose_cov = diag(g('pose_cov_diag'), 6)
            self.twist_cov = diag(g('twist_cov_diag'), 6)
            self.pub = self.create_publisher(Odometry, 'out', 20)
            self.create_subscription(Odometry, 'in', self._odom, 20)
        elif kind == 'imu':
            self.ori_cov = diag(g('orientation_cov_diag'), 3)
            self.gyr_cov = diag(g('angular_velocity_cov_diag'), 3)
            self.acc_cov = diag(g('linear_acceleration_cov_diag'), 3)
            self.pub = self.create_publisher(Imu, 'out', qos_profile_sensor_data)
            self.create_subscription(Imu, 'in', self._imu, qos_profile_sensor_data)
        else:
            raise ValueError(f"msg_type must be 'odom' or 'imu', got {kind!r}")
        self.get_logger().info(f'covariance relay ({kind}), only_if_zero={self.only_if_zero}')

    def _pick(self, current, ours):
        return ours if (not self.only_if_zero or is_all_zero(current)) else current

    def _odom(self, msg: Odometry):
        msg.pose.covariance = self._pick(msg.pose.covariance, self.pose_cov)
        msg.twist.covariance = self._pick(msg.twist.covariance, self.twist_cov)
        self.pub.publish(msg)

    def _imu(self, msg: Imu):
        msg.orientation_covariance = self._pick(msg.orientation_covariance, self.ori_cov)
        msg.angular_velocity_covariance = self._pick(msg.angular_velocity_covariance, self.gyr_cov)
        msg.linear_acceleration_covariance = self._pick(msg.linear_acceleration_covariance, self.acc_cov)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CovarianceRelay()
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

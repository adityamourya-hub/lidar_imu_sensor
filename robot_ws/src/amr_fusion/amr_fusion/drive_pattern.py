"""drive_pattern: drive a repeatable rectangle so every test run has the same motion.

Open-loop on purpose: we want identical commands across runs, and all estimators observe the
same true motion (the ground truth comes from physics, not from these commands).

Default: 3 laps of a 2.0 m x 1.5 m rectangle, clockwise from the spawn point:
(0,0) -> (2,0) -> (2,-1.5) -> (0,-1.5) -> (0,0). That area of the warehouse is clear.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class DrivePattern(Node):

    def __init__(self):
        super().__init__('drive_pattern')
        self.declare_parameter('side_a_m', 2.0)
        self.declare_parameter('side_b_m', 1.5)
        self.declare_parameter('laps', 3)
        self.declare_parameter('linear_speed', 0.25)
        self.declare_parameter('angular_speed', -0.6)   # negative = clockwise
        self.declare_parameter('start_delay_s', 5.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        a, b, v, w = g('side_a_m'), g('side_b_m'), g('linear_speed'), g('angular_speed')
        turn_t = (math.pi / 2) / abs(w)
        lap = [(a / v, v, 0.0), (turn_t, 0.0, w), (b / v, v, 0.0), (turn_t, 0.0, w)] * 2
        self.segments = [(g('start_delay_s'), 0.0, 0.0)] + lap * g('laps') + [(1.0, 0.0, 0.0)]

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.idx = 0
        self.seg_start = None
        self.done = False
        self.create_timer(0.05, self._tick)   # 20 Hz
        total = sum(s[0] for s in self.segments)
        self.get_logger().info(f'{g("laps")} laps, ~{total:.0f} s, path ~{2 * (a + b) * g("laps"):.1f} m')

    def _tick(self):
        if self.done:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:
            return                                   # /clock not received yet (sim time)
        if self.seg_start is None:
            self.seg_start = now
        duration, v, w = self.segments[self.idx]
        if now - self.seg_start >= duration:
            self.idx += 1
            self.seg_start = now
            if self.idx >= len(self.segments):
                self.pub.publish(Twist())
                self.done = True
                self.get_logger().info('pattern finished')
                return
            duration, v, w = self.segments[self.idx]
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = DrivePattern()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

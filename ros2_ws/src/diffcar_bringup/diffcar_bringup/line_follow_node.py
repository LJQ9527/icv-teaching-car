#!/usr/bin/env python3
"""巡线 PID：横向偏差 + 航向偏差 -> 角速度。

符号约定：offset、heading 都是左正，角速度逆时针为正，三者直接相加。
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32


class LineFollowNode(Node):
    def __init__(self):
        super().__init__('line_follow_node')
        d = self.declare_parameter
        self.kp = float(d('kp_offset', 1.6).value)
        self.kh = float(d('kh_heading', 0.9).value)
        self.ki = float(d('ki_offset', 0.0).value)
        self.base_v = float(d('base_speed', 0.28).value)
        self.min_v = float(d('min_speed', 0.10).value)
        self.max_w = float(d('max_angular', 1.2).value)
        rate = float(d('rate_hz', 30.0).value)

        self.offset = 0.0
        self.heading = 0.0
        self.valid = False
        self.integ = 0.0

        self.create_subscription(Float32, 'lane/offset', self._on_offset, 10)
        self.create_subscription(Float32, 'lane/heading', self._on_heading, 10)
        self.create_subscription(Bool, 'lane/valid', self._on_valid, 10)
        self.pub = self.create_publisher(Twist, 'nav/cmd_vel', 10)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info('巡线 PID 已启动')

    def _on_offset(self, msg):
        self.offset = float(msg.data)

    def _on_heading(self, msg):
        self.heading = float(msg.data)

    def _on_valid(self, msg):
        self.valid = bool(msg.data)

    def _tick(self):
        cmd = Twist()
        if not self.valid:
            self.integ = 0.0
            self.pub.publish(cmd)
            return

        self.integ += self.offset * (1.0 / 30.0)
        self.integ = max(-1.0, min(1.0, self.integ))

        w = self.kp * self.offset + self.kh * self.heading + self.ki * self.integ
        w = max(-self.max_w, min(self.max_w, w))

        # 偏得越多越减速，转向大时再降一档，避免扭头时冲出去
        v = self.base_v * (1.0 - min(0.65, abs(self.offset) * 1.2))
        v = max(self.min_v, v)
        if abs(w) > 0.5:
            v *= 0.75

        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = LineFollowNode()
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

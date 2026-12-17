#!/usr/bin/env python3
"""任务状态机：把巡线、限速、避障三路合成唯一一条 /cmd_vel。

状态：CRUISE（正常） -> SLOW（进入限速区） -> BRAKE（前方有障） -> LOST（看不见线）
"""

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Int16, String


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')
        d = self.declare_parameter
        self.hold_s = float(d('sign_hold_s', 6.0).value)
        self.default_limit_kmh = int(d('default_limit_kmh', 40).value)
        rate = float(d('rate_hz', 30.0).value)

        self.nav_v = 0.0
        self.nav_w = 0.0
        self.stop = False
        self.limit_kmh = self.default_limit_kmh
        self.limit_stamp = 0.0
        self.state = 'CRUISE'

        self.create_subscription(Twist, 'nav/cmd_vel', self._on_nav, 10)
        self.create_subscription(Bool, 'safety/stop', self._on_stop, 5)
        self.create_subscription(Int16, 'sign/speed_limit', self._on_sign, 5)
        self.create_subscription(Range, 'ultrasonic/range', self._on_range, 5)

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_state = self.create_publisher(String, 'mission/state', 5)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info('任务状态机已启动，默认限速 %d km/h' % self.default_limit_kmh)

    def _on_nav(self, msg):
        self.nav_v = msg.linear.x
        self.nav_w = msg.angular.z

    def _on_stop(self, msg):
        self.stop = bool(msg.data)

    def _on_sign(self, msg):
        if msg.data > 0:
            self.limit_kmh = int(msg.data)
            self.limit_stamp = time.time()

    def _on_range(self, msg):
        self.clearance = msg.range

    def _tick(self):
        cmd = Twist()

        if self.stop:
            self.state = 'BRAKE'
        elif self.nav_v == 0.0 and self.nav_w == 0.0:
            self.state = 'LOST'
        elif time.time() - self.limit_stamp < self.hold_s:
            self.state = 'SLOW'
        else:
            self.state = 'CRUISE'

        if self.state in ('BRAKE',):
            self.pub.publish(cmd)
            self.pub_state.publish(String(data=self.state))
            return

        v = self.nav_v
        if self.state == 'SLOW':
            cap = self.limit_kmh / 3.6
            v = min(v, cap)
            if v <= 0.01:
                v = 0.0

        cmd.linear.x = float(v)
        cmd.angular.z = float(self.nav_w)
        self.pub.publish(cmd)
        self.pub_state.publish(String(data=self.state))


def main():
    rclpy.init()
    node = MissionNode()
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

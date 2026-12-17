#!/usr/bin/env python3
"""超声波避障：根据车速做超前停车判断。"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32


class ObstacleNode(Node):
    def __init__(self):
        super().__init__('obstacle_node')
        d = self.declare_parameter
        self.stop_m = float(d('stop_distance_m', 0.28).value)
        self.warn_m = float(d('warn_distance_m', 0.50).value)
        self.confirm = int(d('confirm_frames', 3).value)
        self.brake_gain = float(d('brake_lead_s', 0.35).value)

        self.count = 0
        self.v = 0.0

        self.pub_stop = self.create_publisher(Bool, 'safety/stop', 5)
        self.pub_clear = self.create_publisher(Float32, 'safety/clearance', 5)
        self.create_subscription(Range, 'ultrasonic/range', self._on_range, 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 5)
        self.get_logger().info('避障阈值：停 %.2fm，预警 %.2fm' % (self.stop_m, self.warn_m))

    def _on_cmd(self, msg):
        self.v = msg.linear.x

    def _on_range(self, msg: Range):
        dist = msg.range
        dynamic_stop = self.stop_m + max(0.0, self.v) * self.brake_gain
        self.count = self.count + 1 if dist < dynamic_stop else 0

        stop = self.count >= self.confirm
        self.pub_stop.publish(Bool(data=stop))
        self.pub_clear.publish(Float32(data=float(dist)))
        if stop:
            self.get_logger().warn('障碍 %.2fm，停车' % dist, throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = ObstacleNode()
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

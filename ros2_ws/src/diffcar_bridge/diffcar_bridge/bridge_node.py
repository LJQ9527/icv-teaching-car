#!/usr/bin/env python3
"""ESP32-S3 <-> ROS2 网桥。

下行：/cmd_vel (m/s, rad/s) -> 16B UDP 控制帧，50Hz
上行：28B 遥测帧 -> /odom + TF(odom->base_link) + /ultrasonic/range
"""

import math
import socket
import struct
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32
from tf2_ros import TransformBroadcaster

CTRL = struct.Struct('<BBhhB7sH')       # 16 B
TLM = struct.Struct('<BBiihhHHBI3sH')   # 28 B
CTRL_MAGIC = 0xA5
TLM_MAGIC = 0x5A


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def yaw_to_quat(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5))


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')
        d = self.declare_parameter
        self.car_ip = d('car_ip', '192.168.4.1').value
        self.ctrl_port = int(d('ctrl_port', 5005).value)
        self.tlm_port = int(d('tlm_port', 5006).value)
        rate = float(d('ctl_rate_hz', 50.0).value)
        self.max_v = float(d('max_v_mmps', 500.0).value)
        self.max_w = float(d('max_w_mradps', 2500.0).value)
        self.wheel_d = float(d('wheel_diam_mm', 65.0).value)
        self.track = float(d('track_mm', 150.0).value)
        self.enc_cpr = float(d('enc_cpr', 1320.0).value)
        self.sign_l = float(d('left_sign', 1.0).value)
        self.sign_r = float(d('right_sign', 1.0).value)
        self.frame_odom = d('frame_odom', 'odom').value
        self.frame_base = d('frame_base', 'base_link').value
        self.ultra_frame = d('ultrasonic_frame', 'ultrasonic_link').value
        self.ultra_max = float(d('ultrasonic_max_m', 4.0).value)

        self.cpm = self.enc_cpr / (math.pi * self.wheel_d)   # counts per mm
        self.track_m = self.track / 1000.0

        self._v_cmd = 0.0     # m/s
        self._w_cmd = 0.0     # rad/s
        self._estop = False
        self._seq = 0
        self._last_tick_l = None
        self._last_tick_r = None
        self._x = 0.0
        self._y = 0.0
        self._th = 0.0
        self._last_rx = 0.0

        self._tlm_lock = threading.Lock()
        self._tlm = None

        self.pub_odom = self.create_publisher(Odometry, 'odom', 20)
        self.pub_range = self.create_publisher(Range, 'ultrasonic/range', 20)
        self.pub_online = self.create_publisher(Bool, 'esp32/online', 2)
        self.pub_lat = self.create_publisher(Float32, 'esp32/link_latency', 5)
        self.tf_bc = TransformBroadcaster(self)

        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_subscription(Bool, 'esp32/estop', self._on_estop, 2)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', self.tlm_port))
        self.sock.settimeout(0.1)

        self._rx_alive = True
        self._rx = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx.start()

        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            'bridge ready: %s ctrl=%d tlm=%d, %.2f counts/mm'
            % (self.car_ip, self.ctrl_port, self.tlm_port, self.cpm))

    # ---------------- 回调 ----------------
    def _on_cmd(self, msg: Twist):
        self._v_cmd = msg.linear.x
        self._w_cmd = msg.angular.z

    def _on_estop(self, msg: Bool):
        self._estop = bool(msg.data)

    def _rx_loop(self):
        while self._rx_alive and rclpy.ok():
            try:
                data, _ = self.sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(data) != TLM.size:
                continue
            fields = TLM.unpack(data)
            if fields[0] != TLM_MAGIC:
                continue
            if fields[-1] != crc16_ccitt(data[:-2]):
                continue
            with self._tlm_lock:
                self._tlm = fields

    # ---------------- 周期任务 ----------------
    def _tick(self):
        self._send_ctrl()
        self._consume_tlm()

    def _send_ctrl(self):
        v = max(-self.max_v, min(self.max_v, self._v_cmd * 1000.0))
        w = max(-self.max_w, min(self.max_w, self._w_cmd * 1000.0))
        flags = 0x01 if self._estop else 0x00
        body = CTRL.pack(CTRL_MAGIC, self._seq, int(round(v)), int(round(w)),
                         flags, b'\x00' * 7, 0)
        self._seq = (self._seq + 1) & 0xFF
        pkt = body[:-2] + struct.pack('<H', crc16_ccitt(body[:-2]))
        try:
            self.sock.sendto(pkt, (self.car_ip, self.ctrl_port))
        except OSError as e:
            self.get_logger().warning('控制帧发送失败: %s' % e, throttle_duration_sec=2.0)

    def _consume_tlm(self):
        with self._tlm_lock:
            f = self._tlm
            self._tlm = None
        if f is None:
            self.pub_online.publish(Bool(data=False))
            return

        (_magic, _seq, tick_l, tick_r, v_l, v_r, dist_mm, _batt,
         _flags, _ms, _rsv, _crc) = f
        now = self.get_clock().now().to_msg()

        if self._last_tick_l is not None:
            d_l = (tick_l - self._last_tick_l) / self.cpm * self.sign_l
            d_r = (tick_r - self._last_tick_r) / self.cpm * self.sign_r
            ds = 0.5 * (d_l + d_r) / 1000.0
            dth = (d_r - d_l) / 1000.0 / max(self.track_m, 1e-3)
            self._x += ds * math.cos(self._th + 0.5 * dth)
            self._y += ds * math.sin(self._th + 0.5 * dth)
            self._th += dth
        self._last_tick_l = tick_l
        self._last_tick_r = tick_r

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self.frame_odom
        odom.child_frame_id = self.frame_base
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation = yaw_to_quat(self._th)
        odom.pose.covariance[0] = 0.02
        odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.06
        odom.twist.twist.linear.x = 0.5 * (v_l + v_r) / 1000.0
        odom.twist.twist.angular.z = (v_r - v_l) / 1000.0 / max(self.track_m, 1e-3)
        self.pub_odom.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = self.frame_odom
        tf.child_frame_id = self.frame_base
        tf.transform.translation.x = self._x
        tf.transform.translation.y = self._y
        tf.transform.rotation = yaw_to_quat(self._th)
        self.tf_bc.sendTransform(tf)

        rng = Range()
        rng.header.stamp = now
        rng.header.frame_id = self.ultra_frame
        rng.radiation_type = Range.ULTRASOUND
        rng.field_of_view = 0.26
        rng.min_range = 0.02
        rng.max_range = self.ultra_max
        rng.range = self.ultra_max if dist_mm == 0xFFFF else dist_mm / 1000.0
        self.pub_range.publish(rng)

        self.pub_online.publish(Bool(data=True))

    def destroy_node(self):
        self._rx_alive = False
        try:
            self._v_cmd = 0.0
            self._w_cmd = 0.0
            for _ in range(10):
                self._send_ctrl()
        except Exception:  # noqa: BLE001
            pass
        self.sock.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = Esp32Bridge()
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

#!/usr/bin/env python3
"""车道线检测：色彩分割 -> 鸟瞰变换 -> 滑窗拟合 -> 横向偏差与航向偏差。

约定：offset、heading 均为左正右负。
  offset  > 0  车在车道中心左侧，应该左转
  heading > 0  车道方向相对车头偏左，应该左转
"""

import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32
from cv_bridge import CvBridge


class LaneNode(Node):
    def __init__(self):
        super().__init__('lane_node')
        d = self.declare_parameter
        image_topic = d('image_topic', 'camera/image_raw').value
        self.W = int(d('proc_w', 320).value)
        self.H = int(d('proc_h', 240).value)
        self.roi_top = float(d('roi_top', 0.55).value)
        self.white_l_min = int(d('white_l_min', 185).value)
        self.white_s_max = int(d('white_s_max', 85).value)
        ylo = int(d('yellow_h_lo', 15).value)
        yhi = int(d('yellow_h_hi', 40).value)
        self.yellow_lo = (ylo, 90, 90)
        self.yellow_hi = (yhi, 255, 255)
        src = list(d('bev_src', [0.30, 0.66, 0.70, 0.66, 0.98, 1.00, 0.02, 1.00]).value)
        self.range_x = float(d('bev_range_x_m', 1.6).value)
        self.range_z = float(d('bev_range_z_m', 2.0).value)
        self.win_h = int(d('win_h', 20).value)
        self.margin = int(d('margin', 36).value)
        self.min_pts = int(d('min_points', 20).value)
        self.near_z = float(d('near_z_m', 0.35).value)
        self.publish_debug = bool(d('publish_debug', True).value)
        self.show_window = bool(d('debug_raw', False).value)
        self.hold_frames = int(d('hold_frames', 5).value)

        self.W, self.H = self.W, self.H
        s = src
        sp = np.float32([[s[0] * self.W, s[1] * self.H],
                         [s[2] * self.W, s[3] * self.H],
                         [s[4] * self.W, s[5] * self.H],
                         [s[6] * self.W, s[7] * self.H]])
        dp = np.float32([[0, 0], [self.W, 0], [self.W, self.H], [0, self.H]])
        self.M = cv2.getPerspectiveTransform(sp, dp)
        self.sx = self.W / (2.0 * self.range_x)   # 像素 / 米，横向
        self.sz = self.H / self.range_z           # 像素 / 米，纵向

        self.bridge = CvBridge()
        self.last_offset = 0.0
        self.last_heading = 0.0
        self.miss = 0

        self.pub_off = self.create_publisher(Float32, 'lane/offset', 10)
        self.pub_hdg = self.create_publisher(Float32, 'lane/heading', 10)
        self.pub_ok = self.create_publisher(Bool, 'lane/valid', 10)
        self.pub_dbg = self.create_publisher(Image, 'lane/debug', 2)
        self.create_subscription(Image, image_topic, self._on_image, 5)

        self.get_logger().info('车道线检测已启动，鸟瞰 %.0f px/m 横向，%.0f px/m 纵向'
                               % (self.sx, self.sz))

    # ---------------- 图像处理 ----------------
    def _binary(self, img):
        hls = cv2.cvtColor(img, cv2.COLOR_BGR2HLS)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        white = ((hls[:, :, 1] > self.white_l_min) &
                 (hls[:, :, 2] < self.white_s_max)).astype(np.uint8)
        yellow = (cv2.inRange(hsv, self.yellow_lo, self.yellow_hi) > 0).astype(np.uint8)
        b = ((white | yellow) > 0).astype(np.uint8)
        b[:int(self.H * self.roi_top), :] = 0
        return b

    def _scan(self, bev, y0, y1, cx, pts):
        x0 = max(0, cx - self.margin)
        x1 = min(self.W, cx + self.margin)
        ys, xs = np.nonzero(bev[y0:y1, x0:x1])
        if xs.size < self.min_pts:
            return cx
        mx = int(xs.mean()) + x0
        pts.append((mx, (y0 + y1) // 2))
        return mx

    def _window(self, bev):
        hist = np.sum(bev[self.H // 2:, :], axis=0)
        mid = self.W // 2
        lx = int(np.argmax(hist[:mid])) if hist[:mid].sum() > 0 else mid - 45
        rx = mid + int(np.argmax(hist[mid:])) if hist[mid:].sum() > 0 else mid + 45
        lp, rp = [], []
        for y1 in range(self.H - 1, 0, -self.win_h):
            y0 = max(0, y1 - self.win_h)
            lx = self._scan(bev, y0, y1, lx, lp)
            rx = self._scan(bev, y0, y1, rx, rp)
        return lp, rp

    @staticmethod
    def _fit(pts):
        if len(pts) < 4:
            return None
        a = np.array(pts, dtype=np.float32)
        return np.polyfit(a[:, 1], a[:, 0], 2)

    # ---------------- 主回调 ----------------
    def _on_image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn('图像转换失败：%s' % e)
            return

        img = cv2.resize(frame, (self.W, self.H), interpolation=cv2.INTER_AREA)
        binary = self._binary(img)
        bev = cv2.warpPerspective(binary, self.M, (self.W, self.H),
                                  flags=cv2.INTER_NEAREST)
        bev = cv2.morphologyEx(bev, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

        lp, rp = self._window(bev)
        fl, fr = self._fit(lp), self._fit(rp)

        if fl is None or fr is None:
            self.miss += 1
            if self.miss > self.hold_frames:
                self.last_offset *= 0.8
                self.last_heading *= 0.8
            self.pub_off.publish(Float32(data=float(self.last_offset)))
            self.pub_hdg.publish(Float32(data=float(self.last_heading)))
            self.pub_ok.publish(Bool(data=False))
            if self.publish_debug:
                self._publish_debug(img, bev, lp, rp, fl, fr, False)
            return

        self.miss = 0
        y_near = self.H - self.near_z * self.sz
        fc = 0.5 * (fl + fr)
        center_px = float(np.polyval(fc, y_near))
        slope = float(np.polyval(np.polyder(fc), y_near))   # d(px)/d(py)

        offset = (self.W * 0.5 - center_px) / self.sx
        heading = math.atan(slope * self.sz / self.sx)

        offset = max(-1.2, min(1.2, offset))
        heading = max(-0.9, min(0.9, heading))
        self.last_offset, self.last_heading = offset, heading

        self.pub_off.publish(Float32(data=float(offset)))
        self.pub_hdg.publish(Float32(data=float(heading)))
        self.pub_ok.publish(Bool(data=True))

        if self.publish_debug:
            self._publish_debug(img, bev, lp, rp, fl, fr, True)

    def _publish_debug(self, img, bev, lp, rp, fl, fr, ok):
        vis = np.dstack([bev * 255] * 3).astype(np.uint8) if self.show_window else img.copy()
        if self.show_window:
            for pts, color in ((lp, (0, 0, 255)), (rp, (255, 0, 0))):
                for x, y in pts:
                    cv2.circle(vis, (x, y), 3, color, -1)
        for f, color in ((fl, (0, 255, 0)), (fr, (0, 255, 0))):
            if f is None:
                continue
            ys = np.linspace(int(self.H * 0.3), self.H - 1, 24)
            xs = np.polyval(f, ys)
            pts = np.stack([xs, ys], axis=1).astype(np.int32)
            cv2.polylines(vis, [pts], False, color, 2)
        cv2.line(vis, (self.W // 2, 0), (self.W // 2, self.H), (0, 200, 255), 1)
        txt = 'off %+.2fm  hdg %+.2frad  %s' % (self.last_offset, self.last_heading,
                                                'OK' if ok else 'LOST')
        cv2.putText(vis, txt, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                    (0, 255, 0) if ok else (0, 0, 255), 1, cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
        out.header.stamp = self.get_clock().now().to_msg()
        self.pub_dbg.publish(out)


def main():
    rclpy.init()
    node = LaneNode()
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

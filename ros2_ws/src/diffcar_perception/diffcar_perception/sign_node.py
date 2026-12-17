#!/usr/bin/env python3
"""限速标志识别。两种后端：
  backend:=hsv_template  红圈 + 模板匹配，不训练，5 分钟能跑
  backend:=yolo          YOLOv8，需自行采集标注训练，鲁棒得多（详见教程第 6 章）
发布：/sign/speed_limit (Int16, -1 = 未识别)  /sign/label (String)  /sign/debug
"""

import glob
import os

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int16, String
from cv_bridge import CvBridge


class SignNode(Node):
    def __init__(self):
        super().__init__('sign_node')
        d = self.declare_parameter
        image_topic = d('image_topic', 'camera/image_raw').value
        self.backend = d('backend', 'hsv_template').value
        self.model_path = d('model_path', '').value
        self.template_dir = d('template_dir', '').value
        self.min_area = int(d('min_area', 900).value)
        self.score_th = float(d('score_threshold', 0.55).value)
        self.every_n = int(d('process_every_n', 2).value)
        self.publish_debug = bool(d('publish_debug', True).value)

        self.bridge = CvBridge()
        self.pub_lim = self.create_publisher(Int16, 'sign/speed_limit', 5)
        self.pub_lab = self.create_publisher(String, 'sign/label', 5)
        self.pub_dbg = self.create_publisher(Image, 'sign/debug', 2)
        self.create_subscription(Image, image_topic, self._on_image, 5)

        self.idx = 0
        self.templates = []
        self.model = None

        if self.backend == 'hsv_template':
            self._load_templates()
        elif self.backend == 'yolo':
            self._load_yolo()
        else:
            self.get_logger().error('未知 backend：%s' % self.backend)

    # ---------------- 后端初始化 ----------------
    def _template_dir(self):
        if self.template_dir:
            return self.template_dir
        return os.path.join(os.path.expanduser('~'), '.ros', 'sign_templates')

    def _load_templates(self):
        root = self._template_dir()
        files = sorted(glob.glob(os.path.join(root, '*.png')) +
                       glob.glob(os.path.join(root, '*.jpg')))
        for f in files:
            img = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
            if img is None:
                continue
            img = cv2.resize(img, (48, 48))
            name = os.path.splitext(os.path.basename(f))[0]
            self.templates.append((name, img))
        self.get_logger().info('模板目录 %s，加载 %d 个模板' % (root, len(self.templates)))
        if not self.templates:
            self.get_logger().warn('没有模板，先用 tools/collect_sign_templates.py 抓几张')

    def _load_yolo(self):
        try:
            from ultralytics import YOLO  # noqa: F401
        except Exception as e:  # noqa: BLE001
            self.get_logger().error('未安装 ultralytics：pip3 install ultralytics（%s）' % e)
            return
        if not self.model_path or not os.path.exists(self.model_path):
            self.get_logger().error('model_path 不存在：%s' % self.model_path)
            return
        from ultralytics import YOLO
        self.model = YOLO(self.model_path)
        self.get_logger().info('YOLO 模型已加载：%s，类别 %s'
                               % (self.model_path, self.model.names))

    # ---------------- 识别 ----------------
    @staticmethod
    def _parse_label(label):
        s = label.lower().replace('limit', '').replace('speed', '').replace('_', '').strip()
        return int(s) if s.isdigit() else -1

    def _by_template(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        m1 = cv2.inRange(hsv, (0, 90, 60), (10, 255, 255))
        m2 = cv2.inRange(hsv, (160, 90, 60), (180, 255, 255))
        mask = cv2.morphologyEx(m1 | m2, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best = None
        for c in cnts:
            area = cv2.contourArea(c)
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            if w < 24 or h < 24:
                continue
            ar = w / float(h)
            if ar < 0.7 or ar > 1.4:
                continue
            cir = 4.0 * np.pi * area / (cv2.arcLength(c, True) ** 2 + 1e-6)
            if cir < 0.55:
                continue

            pad_w, pad_h = int(w * 0.18), int(h * 0.18)
            inner = frame[y + pad_h:y + h - pad_h, x + pad_w:x + w - pad_w]
            if inner.size == 0:
                continue
            g = cv2.resize(cv2.cvtColor(inner, cv2.COLOR_BGR2GRAY), (48, 48))

            for name, tpl in self.templates:
                score = float(cv2.matchTemplate(g, tpl, cv2.TM_CCOEFF_NORMED)[0][0])
                if score < self.score_th:
                    continue
                if best is None or score > best[0]:
                    best = (score, name, (x, y, w, h))
        return best

    def _by_yolo(self, frame):
        if self.model is None:
            return None
        res = self.model.predict(frame, conf=0.45, imgsz=320, verbose=False)[0]
        if res.boxes is None or len(res.boxes) == 0:
            return None
        i = int(np.argmax(res.boxes.conf.cpu().numpy()))
        conf = float(res.boxes.conf[i].cpu().numpy())
        cls = int(res.boxes.cls[i].cpu().numpy())
        name = str(self.model.names.get(cls, cls))
        xyxy = res.boxes.xyxy[i].cpu().numpy().astype(int)
        box = (int(xyxy[0]), int(xyxy[1]), int(xyxy[2] - xyxy[0]), int(xyxy[3] - xyxy[1]))
        return (conf, name, box)

    def _on_image(self, msg):
        self.idx += 1
        if self.idx % max(1, self.every_n) != 0:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:  # noqa: BLE001
            return

        res = self._by_template(frame) if self.backend == 'hsv_template' else self._by_yolo(frame)

        vis = frame.copy()
        if res is not None:
            score, name, (x, y, w, h) = res
            lim = self._parse_label(name)
            cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(vis, '%s %.2f' % (name, score), (x, max(12, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            self.pub_lim.publish(Int16(data=int(lim)))
            self.pub_lab.publish(String(data=name))
        else:
            cv2.putText(vis, 'no sign', (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 0, 255), 1, cv2.LINE_AA)

        if self.publish_debug:
            out = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
            out.header.stamp = self.get_clock().now().to_msg()
            self.pub_dbg.publish(out)


def main():
    rclpy.init()
    node = SignNode()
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

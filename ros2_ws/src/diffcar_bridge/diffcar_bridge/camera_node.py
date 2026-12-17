#!/usr/bin/env python3
"""MJPEG 取流节点：http://<car>/stream -> /camera/image_raw + /camera/camera_info"""

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

from diffcar_bridge.mjpeg import MjpegReaderThread


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        d = self.declare_parameter
        self.car_ip = d('car_ip', '192.168.4.1').value
        url = d('url', '').value
        self.url = url if url else 'http://%s/stream' % self.car_ip
        self.frame_id = d('frame_id', 'camera_link').value
        self.timeout = float(d('timeout', 3.0).value)
        self.fx = float(d('fx', 280.0).value)
        self.fy = float(d('fy', 280.0).value)
        self.publish_debug_string = bool(d('log_fps', True).value)

        self.bridge = CvBridge()
        self.pub_img = self.create_publisher(Image, 'camera/image_raw', 5)
        self.pub_info = self.create_publisher(CameraInfo, 'camera/camera_info', 5)

        self.reader = MjpegReaderThread(self.url, self.timeout, self.get_logger())
        self.reader.start()
        self.get_logger().info('拉流地址：%s' % self.url)

        self.create_timer(0.005, self._poll)
        self.create_timer(5.0, self._report)

    def _poll(self):
        jpg, stamp = self.reader.take()
        if jpg is None:
            return
        buf = np.frombuffer(jpg, dtype=np.uint8)
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if frame is None:
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.pub_img.publish(msg)

        info = CameraInfo()
        info.header = msg.header
        info.width = frame.shape[1]
        info.height = frame.shape[0]
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [self.fx, 0.0, info.width / 2.0,
                  0.0, self.fy, info.height / 2.0,
                  0.0, 0.0, 1.0]
        info.p = [self.fx, 0.0, info.width / 2.0, 0.0,
                  0.0, self.fy, info.height / 2.0, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        self.pub_info.publish(info)

    def _report(self):
        if self.publish_debug_string:
            self.get_logger().info('图传 %.1f fps, 状态 %s'
                                   % (self.reader.fps, '在线' if self.reader.online else '掉线'))

    def destroy_node(self):
        self.reader.stop()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraNode()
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

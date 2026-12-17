#!/usr/bin/env python3
"""抓限速牌模板：从图传取帧，拖框选中白色盘面，回车保存到 ~/.ros/sign_templates。

用法：
  python3 tools/collect_sign_templates.py --car 192.168.4.1
  每帧看到牌子后按空格暂停，鼠标拖框，然后回车；终端输入名字（如 limit_40）。
"""

import argparse
import os
import socket
import struct  # noqa: F401
import urllib.parse

import cv2
import numpy as np


def grab(host, port=80, path='/stream'):
    s = socket.create_connection((host, port), 3.0)
    s.settimeout(3.0)
    s.sendall(('GET %s HTTP/1.0\r\nHost: %s\r\n\r\n' % (path, host)).encode())
    buf = bytearray()
    while b'\r\n\r\n' not in buf:
        buf += s.recv(65536)
    _, _, rest = bytes(buf).partition(b'\r\n\r\n')
    buf = bytearray(rest)
    while True:
        a = buf.find(b'\xff\xd8')
        if a >= 0:
            b = buf.find(b'\xff\xd9', a + 2)
            if b > a:
                jpg = bytes(buf[a:b + 2])
                del buf[:b + 2]
                s.close()
                return cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        buf += s.recv(65536)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--car', default='192.168.4.1')
    ap.add_argument('--out', default=os.path.expanduser('~/.ros/sign_templates'))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    print('按 s 抓帧取模板，按 q 退出。模板目录：%s' % args.out)
    while True:
        img = grab(args.car)
        if img is None:
            print('取帧失败')
            break
        cv2.imshow('preview', img)
        k = cv2.waitKey(120) & 0xFF
        if k == ord('q'):
            break
        if k != ord('s'):
            continue

        roi = cv2.selectROI('crop', img, showCrosshair=True, fromCenter=False)
        cv2.destroyWindow('crop')
        x, y, w, h = [int(v) for v in roi]
        if w < 8 or h < 8:
            continue
        name = input('模板名（如 limit_40，直接回车跳过）：').strip()
        if not name:
            continue
        path = os.path.join(args.out, name + '.png')
        cv2.imwrite(path, img[y:y + h, x:x + w])
        print('已保存 %s（%dx%d）' % (path, w, h))

    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()

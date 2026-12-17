#!/usr/bin/env python3
"""不装 ROS 也能验链路：拉 MJPEG 看帧率，50Hz 发 UDP 控制，收遥测打印。

用法：
  python3 tools/check_link.py --car 192.168.4.1                # 只看图与遥测
  python3 tools/check_link.py --car 192.168.4.1 --v 150        # 怠速前进
  python3 tools/check_link.py --car 192.168.4.1 --v 150 --w 300
  python3 tools/check_link.py --car 192.168.4.1 --no-video --v 100 --seconds 5
"""

import argparse
import socket
import struct
import sys
import threading
import time
import urllib.parse

import cv2
import numpy as np

CTRL = struct.Struct('<BBhhB7sH')
TLM = struct.Struct('<BBiihhHHBI3sH')


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


class Stream:
    def __init__(self, url, timeout=3.0):
        u = urllib.parse.urlparse(url)
        self.host, self.port = u.hostname, u.port or 80
        self.path = u.path or '/stream'
        self.timeout = timeout
        self.buf = bytearray()
        self.sock = socket.create_connection((self.host, self.port), timeout)
        self.sock.settimeout(timeout)
        self.sock.sendall(('GET %s HTTP/1.0\r\nHost: %s\r\n\r\n'
                           % (self.path, self.host)).encode())
        while b'\r\n\r\n' not in self.buf:
            d = self.sock.recv(65536)
            if not d:
                raise ConnectionError('响应头阶段断开')
            self.buf += d
        _, _, rest = bytes(self.buf).partition(b'\r\n\r\n')
        self.buf = bytearray(rest)

    def read(self):
        while True:
            s = self.buf.find(b'\xff\xd8')
            if s >= 0:
                e = self.buf.find(b'\xff\xd9', s + 2)
                if e > s:
                    jpg = bytes(self.buf[s:e + 2])
                    del self.buf[:e + 2]
                    return jpg
            elif len(self.buf) > 4 * 1024 * 1024:
                self.buf = bytearray()
            d = self.sock.recv(65536)
            if not d:
                raise ConnectionError('流结束')
            self.buf += d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--car', default='192.168.4.1')
    ap.add_argument('--v', type=float, default=0.0, help='线速度 mm/s')
    ap.add_argument('--w', type=float, default=0.0, help='角速度 mrad/s')
    ap.add_argument('--seconds', type=float, default=15.0)
    ap.add_argument('--no-video', action='store_true')
    ap.add_argument('--save', default='')
    args = ap.parse_args()

    ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tlm = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tlm.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    tlm.bind(('0.0.0.0', 5006))
    tlm.setblocking(False)

    stop = threading.Event()

    def sender():
        seq = 0
        while not stop.is_set():
            body = CTRL.pack(0xA5, seq, int(args.v), int(args.w), 0, b'\x00' * 7, 0)
            seq = (seq + 1) & 0xFF
            ctl.sendto(body[:-2] + struct.pack('<H', crc16(body[:-2])),
                       (args.car, 5005))
            time.sleep(0.02)

    threading.Thread(target=sender, daemon=True).start()

    stream = None
    if not args.no_video:
        try:
            stream = Stream('http://%s/stream' % args.car, 3.0)
            print('[ok] 图传已连上 %s' % args.car)
        except Exception as e:  # noqa: BLE001
            print('[!!] 图传连不上：%s' % e)
            return 1

    t0 = time.time()
    frames = 0
    fps_t0 = time.time()
    last_tlm = None

    try:
        while time.time() - t0 < args.seconds:
            if stream is not None:
                jpg = stream.read()
                frames += 1
                if args.save:
                    pass
                img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    cv2.imshow('check_link', img)
                    if cv2.waitKey(1) & 0xFF == 27:
                        break

            try:
                data, _ = tlm.recvfrom(256)
                if len(data) == TLM.size:
                    f = TLM.unpack(data)
                    if f[0] == 0x5A and f[-1] == crc16(data[:-2]):
                        last_tlm = f
            except BlockingIOError:
                pass

            if time.time() - fps_t0 >= 1.0:
                dt = time.time() - fps_t0
                line = '[%.0fs] %.1f fps' % (time.time() - t0, frames / dt)
                if last_tlm:
                    _, _, tl, tr, vl, vr, dist, batt, flg, ms, _, _ = last_tlm
                    line += ' | tick %d/%d  v %d/%d mm/s  dist %d mm  link %d' % (
                        tl, tr, vl, vr, dist, flg & 1)
                else:
                    line += ' | 没收到遥测（检查防火墙 5006/UDP，或 IP 不对）'
                print(line)
                frames = 0
                fps_t0 = time.time()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        cv2.destroyAllWindows()
        print('[done] 已停发控制帧，车会在 300ms 内自动停车')
    return 0


if __name__ == '__main__':
    sys.exit(main())

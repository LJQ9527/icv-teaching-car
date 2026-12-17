#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""上位机环境自检。

目的：在装 ROS2、跑 launch 之前，先把「电脑这边的问题」和「车那边的问题」分开。
只用标准库，没装 ROS2 也能跑。

用法：
    python3 tools/preflight.py
    python3 tools/preflight.py --car 192.168.4.1
    python3 tools/preflight.py --car 192.168.4.1 --udp     # 需另开终端跑 check_link --v 0

退出码：全部通过为 0，存在 FAIL 为 1。
"""

import argparse
import importlib.util
import os
import platform
import shutil
import socket
import struct
import sys
import time

OK = '[ OK ]'
WARN = '[WARN]'
FAIL = '[FAIL]'

_results = []


def record(level, name, detail='', fix=''):
    _results.append((level, name))
    print('%s %s' % (level, name))
    if detail:
        print('       %s' % detail)
    if fix and level != OK:
        print('       怎么修: %s' % fix)


def check_platform():
    v = sys.version_info
    if v >= (3, 10):
        record(OK, 'Python 版本', '%d.%d.%d' % (v.major, v.minor, v.micro))
    else:
        record(FAIL, 'Python 版本', '%d.%d.%d，需要 3.10 以上' % (v.major, v.minor, v.micro),
               'Ubuntu 22.04 自带 3.10；版本不对说明系统不是 22.04')

    try:
        with open('/etc/os-release', encoding='utf-8') as f:
            text = f.read()
    except OSError:
        record(WARN, '操作系统', '%s，本教程只验证过 Ubuntu 22.04' % platform.system())
        return

    pretty = ''
    for line in text.splitlines():
        if line.startswith('PRETTY_NAME='):
            pretty = line.split('=', 1)[1].strip().strip('"')
    if 'Ubuntu' in text and '22.04' in text:
        record(OK, '操作系统', pretty or 'Ubuntu 22.04')
    else:
        record(FAIL, '操作系统', pretty or '未知', 'ROS2 Humble 只支持 Ubuntu 22.04，别在 20.04 或 24.04 上硬装')


def check_ros():
    distro = os.environ.get('ROS_DISTRO', '')
    if distro == 'humble':
        record(OK, 'ROS2 环境', 'ROS_DISTRO=humble 已生效')
    elif distro:
        record(FAIL, 'ROS2 环境', 'ROS_DISTRO=%s，本教程用 humble' % distro,
               'source /opt/ros/humble/setup.bash')
    else:
        record(WARN, 'ROS2 环境', 'ROS_DISTRO 为空，说明当前终端没 source',
               'source /opt/ros/humble/setup.bash；只验链路时可以忽略此项')

    for cmd, hint in (('ros2', '装 ROS2 Humble'),
                      ('colcon', 'sudo apt install python3-colcon-common-extensions')):
        path = shutil.which(cmd)
        if path:
            record(OK, '%s 命令' % cmd, path)
        else:
            record(WARN, '%s 命令' % cmd, 'PATH 里没有', hint)


def check_modules():
    # 图传和桥接必需 numpy、cv2；ROS 侧需要 rclpy、cv_bridge
    for mod, hard in (('numpy', True), ('cv2', True), ('rclpy', False), ('cv_bridge', False)):
        if importlib.util.find_spec(mod) is not None:
            record(OK, '模块 %s' % mod, '已安装')
        elif hard:
            record(FAIL, '模块 %s' % mod, '没装，桥接节点起不来',
                   'sudo apt install python3-%s' % ('opencv' if mod == 'cv2' else mod))
        else:
            record(WARN, '模块 %s' % mod, '没装（只在 ROS 侧用到）',
                   'sudo apt install ros-humble-%s' % ('cv-bridge' if mod == 'cv_bridge' else mod))


def check_stream(car, timeout=4.0):
    t0 = time.time()
    try:
        sock = socket.create_connection((car, 80), timeout=timeout)
    except OSError as e:
        record(FAIL, 'TCP %s:80' % car, '连不上：%s' % e,
               '先 ping 车 IP；不通说明电脑和车不在同一网段；通了但连不上端口，查固件是否启动 httpd')
        return

    record(OK, 'TCP %s:80' % car, '端口可连')
    sock.settimeout(timeout)
    try:
        req = ('GET /stream HTTP/1.0\r\nHost: %s\r\nAccept: */*\r\n'
               'Connection: close\r\n\r\n') % car
        sock.sendall(req.encode())

        buf = b''
        while b'\r\n\r\n' not in buf:
            chunk = sock.recv(4096)
            if not chunk:
                raise ConnectionError('响应头阶段连接被关闭')
            buf += chunk
        head, _, rest = buf.partition(b'\r\n\r\n')
        status = head.split(b'\r\n')[0].decode('latin-1', 'replace')

        if '200' not in status:
            record(FAIL, 'HTTP /stream', status, '确认固件里 /stream 的 handler 已注册')
            return

        data = rest
        while b'\xff\xd8' not in data and len(data) < 2 * 1024 * 1024:
            chunk = sock.recv(65536)
            if not chunk:
                break
            data += chunk

        if b'\xff\xd8' in data:
            record(OK, 'HTTP /stream', '收到首帧 JPEG，耗时 %.2f s' % (time.time() - t0))
        else:
            record(FAIL, 'HTTP /stream', '响应头正常但没拿到 JPEG 帧',
                   '看串口日志里摄像头初始化是否成功；FPC 排线插反会导致全黑')
    except (OSError, ConnectionError) as e:
        record(FAIL, 'HTTP /stream', str(e), '先用 tools/check_link.py --v 0 单独验一次')
    finally:
        try:
            sock.close()
        except OSError:
            pass


def check_telemetry(port, seconds):
    """监听遥测端口。车只往「最近发过控制帧的地址」回包，所以要先让 check_link 在发。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(('0.0.0.0', port))
    except OSError as e:
        record(FAIL, 'UDP %d 遥测' % port, '端口被占用：%s' % e,
               '先停掉 esp32_bridge（ros2 launch），同一个端口不能开两次')
        sock.close()
        return

    sock.settimeout(0.5)
    print('       监听 %d 端口 %d 秒。这期间请在另一个终端跑:' % (port, seconds))
    print('       python3 tools/check_link.py --car <车IP> --v 0')

    count = 0
    first = None
    sender = None
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            data, addr = sock.recvfrom(512)
        except socket.timeout:
            continue
        count += 1
        if first is None:
            first, sender = data, addr
    sock.close()

    if count == 0:
        record(FAIL, 'UDP %d 遥测' % port, '%d 秒内一帧都没收到' % seconds,
               '确认 check_link 在发；确认车和电脑同网段；确认没有别的程序占着这个端口')
        return

    if len(first) == 28:
        seq, flags = struct.unpack_from('<BB', first, 0)
        record(OK, 'UDP %d 遥测' % port,
               '%d 秒收到 %d 帧，来自 %s:%d，帧长 28，seq=%d flags=0x%02X'
               % (seconds, count, sender[0], sender[1], seq, flags))
    else:
        record(WARN, 'UDP %d 遥测' % port,
               '%d 秒收到 %d 帧，但帧长 %d，协议期望 28' % (seconds, count, len(first)),
               '固件和 ROS 侧协议版本不一致，检查 protocol.h 与 bridge_node.py')


def main():
    ap = argparse.ArgumentParser(description='上位机环境自检')
    ap.add_argument('--car', help='小车 IP，例如 192.168.4.1；不给则只查本机')
    ap.add_argument('--udp', action='store_true',
                    help='同时监听遥测端口，需另开终端跑 check_link.py --v 0')
    ap.add_argument('--udp-port', type=int, default=5006)
    ap.add_argument('--seconds', type=float, default=5.0)
    args = ap.parse_args()

    print('=' * 56)
    print(' 上位机环境自检')
    print('=' * 56)

    print('\n-- 系统与环境 --')
    check_platform()
    check_ros()
    check_modules()

    if args.car:
        print('\n-- 小车链路 --')
        check_stream(args.car)
        if args.udp:
            check_telemetry(args.udp_port, args.seconds)
        else:
            print('%s UDP 遥测未检查，加 --udp 并另开终端跑 check_link.py --v 0' % WARN)
    else:
        print('\n-- 小车链路 --')
        print('%s 未指定 --car，跳过链路检查' % WARN)

    fails = [n for lv, n in _results if lv == FAIL]
    warns = [n for lv, n in _results if lv == WARN]

    print('\n' + '=' * 56)
    if fails:
        print(' 结果: %d 项失败，%d 项提示%s' % (len(fails), len(warns), '：' + '、'.join(fails)))
    else:
        print(' 结果: 全部通过' + ('（%d 项提示）' % len(warns) if warns else ''))
    print('=' * 56)
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())

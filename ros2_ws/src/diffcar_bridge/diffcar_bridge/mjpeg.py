"""MJPEG over HTTP 取流：不依赖 OpenCV 的 VideoCapture，链路自己解析，方便讲清楚协议。"""

import socket
import time
import urllib.parse


class MjpegStream:
    def __init__(self, url, timeout=3.0, read_size=65536):
        u = urllib.parse.urlparse(url)
        self.host = u.hostname
        self.port = u.port or 80
        self.path = u.path or '/stream'
        if u.query:
            self.path += '?' + u.query
        self.timeout = timeout
        self.read_size = read_size
        self.sock = None
        self.buf = bytearray()

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        self.buf = bytearray()

    def connect(self):
        self.close()
        self.sock = socket.create_connection((self.host, self.port), self.timeout)
        self.sock.settimeout(self.timeout)
        req = ('GET %s HTTP/1.0\r\nHost: %s\r\nAccept: */*\r\n'
               'Connection: close\r\n\r\n') % (self.path, self.host)
        self.sock.sendall(req.encode())

        # 吃掉响应头
        while b'\r\n\r\n' not in self.buf:
            chunk = self.sock.recv(self.read_size)
            if not chunk:
                raise ConnectionError('连接在响应头阶段中断')
            self.buf += chunk
        head, _, rest = bytes(self.buf).partition(b'\r\n\r\n')
        if b'200' not in head.split(b'\r\n')[0]:
            raise ConnectionError('HTTP 异常: %r' % head.split(b'\r\n')[0])
        self.buf = bytearray(rest)

    def read_jpeg(self, timeout=None):
        """返回一帧完整 JPEG 字节串；抛 ConnectionError 表示链路断开。"""
        if timeout is not None and self.sock is not None:
            self.sock.settimeout(timeout)

        while True:
            start = self.buf.find(b'\xff\xd8')
            if start >= 0:
                end = self.buf.find(b'\xff\xd9', start + 2)
                if end > start:
                    jpg = bytes(self.buf[start:end + 2])
                    del self.buf[:end + 2]
                    return jpg
            elif len(self.buf) > 4 * 1024 * 1024:
                self.buf = bytearray()

            chunk = self.sock.recv(self.read_size)
            if not chunk:
                raise ConnectionError('取流结束')
            self.buf += chunk


class MjpegReaderThread:
    """后台线程只负责取帧，主线程通过 take() 拿最新一帧，避免 ROS 回调阻塞在 socket 上。"""

    def __init__(self, url, timeout=3.0, logger=None):
        import threading
        self.url = url
        self.timeout = timeout
        self.logger = logger
        self._lock = threading.Lock()
        self._jpeg = None
        self._stamp = 0.0
        self._fps = 0.0
        self._ok = False
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._th.start()

    def stop(self):
        self._stop.set()

    @property
    def fps(self):
        return self._fps

    @property
    def online(self):
        return self._ok

    def take(self):
        """返回 (jpeg, stamp) 并清空，无新帧返回 (None, 0.0)。"""
        with self._lock:
            if self._jpeg is None:
                return None, 0.0
            jpg, stamp = self._jpeg, self._stamp
            self._jpeg = None
            return jpg, stamp

    def _run(self):
        stream = MjpegStream(self.url, self.timeout)
        while not self._stop.is_set():
            try:
                stream.connect()
                self._ok = True
                cnt = 0
                t0 = time.time()
                while not self._stop.is_set():
                    jpg = stream.read_jpeg()
                    with self._lock:
                        self._jpeg = jpg
                        self._stamp = time.time()
                    cnt += 1
                    dt = time.time() - t0
                    if dt >= 1.0:
                        self._fps = cnt / dt
                        cnt = 0
                        t0 = time.time()
            except Exception as e:  # noqa: BLE001
                self._ok = False
                if self.logger:
                    self.logger.warning('图传断开，1s 后重连：%s' % e)
                stream.close()
                time.sleep(1.0)
        stream.close()

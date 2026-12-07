"""从 Windows 端 camera_server.py 读取 MJPEG 画面（在后台线程里运行）。"""
import struct
import threading
import time
import urllib.request

import cv2
import numpy as np

# 不走任何 http 代理：摄像头服务器就在本机
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def default_gateway_ip():
    """读取默认网关 IP。WSL2 (NAT 模式) 里，默认网关就是 Windows 主机。"""
    try:
        with open('/proc/net/route') as f:
            for line in f.readlines()[1:]:
                parts = line.split()
                if len(parts) >= 3 and parts[1] == '00000000':
                    return '.'.join(str(b) for b in struct.pack('<L', int(parts[2], 16)))
    except OSError:
        pass
    return None


def candidate_urls(port):
    hosts = ['127.0.0.1']  # WSL 镜像网络模式下，localhost 就能连到 Windows
    gw = default_gateway_ip()
    if gw:
        hosts.append(gw)
    hosts.append('host.docker.internal')
    return [f'http://{h}:{port}/stream' for h in hosts]


def probe(stream_url, timeout=1.5):
    snap = stream_url.replace('/stream', '/snapshot.jpg')
    try:
        with _OPENER.open(snap, timeout=timeout) as r:
            return r.status == 200
    except Exception:
        return False


class MjpegReader(threading.Thread):
    """持续读取 MJPEG 流，只保留最新的一帧。"""

    def __init__(self, url, port, logger):
        super().__init__(daemon=True)
        self._url = None if url in ('', 'auto') else url
        self._port = port
        self._log = logger
        self._lock = threading.Lock()
        self._frame = None
        self._stamp = 0.0
        self._stop = threading.Event()

    @property
    def url(self):
        return self._url

    def latest(self):
        """返回 (frame, 接收时间)；还没有画面时 frame 为 None。"""
        with self._lock:
            return self._frame, self._stamp

    def stop(self):
        self._stop.set()

    def _find_server(self):
        tried = candidate_urls(self._port)
        for u in tried:
            if probe(u):
                return u
        self._log.warning(
            'Camera server not found. Tried: ' + ', '.join(tried) +
            '. Is camera_server.py running on Windows? (retrying...)',
            throttle_duration_sec=5.0)
        return None

    def run(self):
        while not self._stop.is_set():
            url = self._url or self._find_server()
            if url is None:
                time.sleep(1.0)
                continue
            try:
                with _OPENER.open(url, timeout=5) as resp:
                    if self._url is None:
                        self._log.info(f'Connected to camera server: {url}')
                    self._url = url
                    self._read_stream(resp)
            except Exception as e:  # 断开或连不上：稍后重试
                self._log.warning(f'Camera stream error ({url}): {e} -- retrying',
                               throttle_duration_sec=5.0)
                time.sleep(1.0)

    def _read_stream(self, resp):
        buf = b''
        while not self._stop.is_set():
            chunk = resp.read(8192)
            if not chunk:
                return
            buf += chunk
            while True:
                start = buf.find(b'\xff\xd8')            # JPEG 开头
                end = buf.find(b'\xff\xd9', start + 2)    # JPEG 结尾
                if start == -1 or end == -1:
                    break
                jpg = buf[start:end + 2]
                buf = buf[end + 2:]
                frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    with self._lock:
                        self._frame = frame
                        self._stamp = time.time()
            if len(buf) > 4_000_000:  # 防止异常数据把内存撑爆
                buf = b''

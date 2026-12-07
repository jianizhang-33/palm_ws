"""
Windows 端摄像头服务器
======================
WSL / Docker 容器读不到电脑摄像头，所以由 Windows 这边读摄像头，
再通过 HTTP (MJPEG 流) 把画面发给容器里的 ROS2 节点 palm_detector。

用法（在 Windows PowerShell 里）:
    conda activate myenv310
    pip install opencv-python
    python camera_server.py              # 默认摄像头 0，端口 8080
    python camera_server.py --camera 1   # 换一个摄像头
    python camera_server.py --fake       # 没有摄像头时，用测试画面检查网络是否通

在浏览器打开 http://127.0.0.1:8080 可以看到画面。
第一次运行如果弹出 Windows 防火墙提示，请勾选“专用网络”和“公用网络”并允许。
"""
import argparse
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

_latest_jpg = None
_lock = threading.Lock()
_fps = 15


def _set_latest(jpg_bytes):
    global _latest_jpg
    with _lock:
        _latest_jpg = jpg_bytes


def _get_latest():
    with _lock:
        return _latest_jpg


class StreamHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):  # 不打印每个请求，保持终端干净
        pass

    def do_GET(self):
        if self.path.startswith('/stream'):
            self._send_stream()
        elif self.path.startswith('/snapshot.jpg'):
            self._send_snapshot()
        else:
            body = (b'<html><body style="margin:0;background:#111">'
                    b'<img src="/stream" style="width:100%"></body></html>')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    def _send_snapshot(self):
        jpg = _get_latest()
        if jpg is None:
            self.send_error(503, 'camera not ready')
            return
        self.send_response(200)
        self.send_header('Content-Type', 'image/jpeg')
        self.send_header('Content-Length', str(len(jpg)))
        self.end_headers()
        self.wfile.write(jpg)

    def _send_stream(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-cache')
        self.end_headers()
        last = None
        try:
            while True:
                jpg = _get_latest()
                if jpg is not None and jpg is not last:
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n')
                    self.wfile.write(f'Content-Length: {len(jpg)}\r\n\r\n'.encode())
                    self.wfile.write(jpg)
                    self.wfile.write(b'\r\n')
                    last = jpg
                time.sleep(1.0 / (_fps * 2))
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass  # 客户端断开，正常


class CameraHTTPServer(ThreadingHTTPServer):
    # Windows 上如果允许地址复用，第二个程序也能绑定同一端口，导致“卡住不报错”。
    allow_reuse_address = os.name != 'nt'
    daemon_threads = True


def _local_ips():
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    return sorted(ips)


def _fake_frame(t, w, h):
    """测试画面：一个移动的圆，用来检查网络是否通。"""
    img = np.full((h, w, 3), 40, np.uint8)
    cx = int(w / 2 + w / 3 * np.sin(t))
    cy = int(h / 2 + h / 3 * np.cos(t * 0.7))
    cv2.circle(img, (cx, cy), 40, (0, 200, 255), -1)
    cv2.putText(img, 'FAKE CAMERA ' + time.strftime('%H:%M:%S'), (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    return img


def main():
    global _fps
    parser = argparse.ArgumentParser(description='Webcam -> MJPEG HTTP stream')
    parser.add_argument('--camera', type=int, default=0, help='摄像头编号 (默认 0)')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=15)
    parser.add_argument('--no-mirror', action='store_true',
                        help='不做镜像翻转（默认翻转，像照镜子一样，手往右画面也往右）')
    parser.add_argument('--preview', action='store_true', help='在 Windows 上显示预览窗口')
    parser.add_argument('--fake', action='store_true', help='不用摄像头，发送测试画面')
    args = parser.parse_args()
    _fps = args.fps

    cap = None
    if not args.fake:
        backend = cv2.CAP_DSHOW if hasattr(cv2, 'CAP_DSHOW') else cv2.CAP_ANY
        cap = cv2.VideoCapture(args.camera, backend)
        if not cap.isOpened():
            cap = cv2.VideoCapture(args.camera)
        if not cap.isOpened():
            raise SystemExit(f'打不开摄像头 {args.camera}。试试 --camera 1，'
                             f'或者检查是否有别的程序（Teams/Zoom/相机）正在占用摄像头。')
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    try:
        server = CameraHTTPServer(('0.0.0.0', args.port), StreamHandler)
    except OSError:
        if cap is not None:
            cap.release()
        raise SystemExit(
            f'端口 {args.port} 已被占用：很可能上一次的 camera_server.py 还在运行。\n'
            f'在 PowerShell 运行  netstat -ano | findstr :{args.port}  找到最后一列的 PID，\n'
            f'再运行  Stop-Process -Id <PID>  关掉它；或者换个端口: --port 8081')
    threading.Thread(target=server.serve_forever, daemon=True).start()

    print('=' * 60)
    print(f'摄像头服务器已启动，端口 {args.port}')
    print(f'  本机浏览器查看:  http://127.0.0.1:{args.port}')
    for ip in _local_ips():
        print(f'  其他地址:        http://{ip}:{args.port}/stream')
    print('容器里的 palm_detector 默认会自动寻找这个服务器。')
    print('按 Ctrl+C 停止' + ('，或在预览窗口按 q' if args.preview else ''))
    print('=' * 60)

    t0 = time.time()
    fails = 0
    try:
        while True:
            if args.fake:
                frame = _fake_frame(time.time() - t0, args.width, args.height)
                time.sleep(1.0 / args.fps)
            else:
                ok, frame = cap.read()
                if not ok:
                    fails += 1
                    if fails == 40:
                        print('警告：摄像头打开了，但读不到画面。可能被别的程序占用'
                              '（上一次的 camera_server、相机 App、Teams/Zoom、浏览器网页）。'
                              '关掉它们后按 Ctrl+C 重新运行。')
                    time.sleep(0.05)
                    continue
                if fails >= 40:
                    print('摄像头画面恢复了。')
                fails = 0
                if not args.no_mirror:
                    frame = cv2.flip(frame, 1)
            ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                _set_latest(jpg.tobytes())
            if args.preview:
                cv2.imshow('camera_server (q to quit)', frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()
        print('已停止')


if __name__ == '__main__':
    main()
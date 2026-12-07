"""palm_detector 节点：用摄像头判断手掌是张开还是握拳，并给出手的位置。

发布的话题:
    /palm/state        std_msgs/Int32            0 = 没有手, 1 = 张开, 2 = 握拳
    /palm/position     geometry_msgs/PointStamped
                           x, y: 手掌中心在画面里的位置 (0~1，左上角是 0,0)
                           z:    手掌大小 (手离摄像头越近越大)
    /palm/debug_image  sensor_msgs/Image          画了关键点的画面（可用 rqt_image_view 查看）

参数:
    stream_url   摄像头服务器地址，默认 'auto' 自动寻找 Windows 上的 camera_server.py
    port         自动寻找时使用的端口，默认 8080
    model_path   MediaPipe 模型路径，为空时自动下载到 ~/.cache/palm_detector/
    rate         处理频率 (Hz)，默认 15
"""
import os
import time
import urllib.request

import cv2
import mediapipe as mp
from mediapipe.tasks.python import vision

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

from palm_detector import hand_logic as hl
from palm_detector.stream_reader import MjpegReader

MODEL_URL = ('https://storage.googleapis.com/mediapipe-models/hand_landmarker/'
             'hand_landmarker/float16/latest/hand_landmarker.task')
DEFAULT_MODEL = os.path.expanduser('~/.cache/palm_detector/hand_landmarker.task')

# 画骨架用的连线
HAND_CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
                    (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15),
                    (15, 16), (13, 17), (0, 17), (17, 18), (18, 19), (19, 20)]


def ensure_model(path, logger):
    if os.path.isfile(path):
        return path
    os.makedirs(os.path.dirname(path), exist_ok=True)
    logger.info(f'Downloading MediaPipe hand model to {path} ...')
    urllib.request.urlretrieve(MODEL_URL, path + '.part')
    os.replace(path + '.part', path)
    logger.info('Model downloaded.')
    return path


class PalmDetector(Node):
    def __init__(self):
        super().__init__('palm_detector')
        self.declare_parameter('stream_url', 'auto')
        self.declare_parameter('port', 8080)
        self.declare_parameter('model_path', '')
        self.declare_parameter('rate', 15.0)
        self.declare_parameter('publish_debug_image', True)

        model = self.get_parameter('model_path').value or DEFAULT_MODEL
        model = ensure_model(model, self.get_logger())
        options = vision.HandLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=model),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=1,
            min_hand_detection_confidence=0.6,
            min_hand_presence_confidence=0.5,
            min_tracking_confidence=0.5)
        self.landmarker = vision.HandLandmarker.create_from_options(options)

        self.state_pub = self.create_publisher(Int32, 'palm/state', 10)
        self.pos_pub = self.create_publisher(PointStamped, 'palm/position', 10)
        self.img_pub = self.create_publisher(Image, 'palm/debug_image', 2)
        self.publish_debug = self.get_parameter('publish_debug_image').value

        self.reader = MjpegReader(self.get_parameter('stream_url').value,
                                  self.get_parameter('port').value,
                                  self.get_logger())
        self.reader.start()

        self.filter = hl.StateFilter(window=5)
        self.last_logged_state = None
        self.last_frame_stamp = 0.0
        self.t0 = time.monotonic()
        self.last_ts_ms = -1

        rate = float(self.get_parameter('rate').value)
        self.timer = self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info('palm_detector started. Waiting for camera frames...')

    def on_timer(self):
        frame, stamp = self.reader.latest()
        if frame is None or stamp == self.last_frame_stamp:
            return  # 还没有新画面
        self.last_frame_stamp = stamp

        h, w = frame.shape[:2]
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        ts_ms = int((time.monotonic() - self.t0) * 1000)
        if ts_ms <= self.last_ts_ms:     # VIDEO 模式要求时间戳严格递增
            ts_ms = self.last_ts_ms + 1
        self.last_ts_ms = ts_ms
        result = self.landmarker.detect_for_video(mp_image, ts_ms)

        now = self.get_clock().now().to_msg()
        if result.hand_landmarks:
            lms = [(p.x, p.y, p.z) for p in result.hand_landmarks[0]]
            pts = hl.to_pixels(lms, w, h)
            state = self.filter.update(hl.classify(pts))
            cx, cy = hl.palm_center(lms)
            size = hl.palm_size(lms)

            pos = PointStamped()
            pos.header.stamp = now
            pos.header.frame_id = 'camera_image'
            pos.point.x, pos.point.y, pos.point.z = float(cx), float(cy), float(size)
            self.pos_pub.publish(pos)
        else:
            self.filter.reset()
            state, pts, cx, cy = hl.NO_HAND, None, None, None

        self.state_pub.publish(Int32(data=state))
        if state != self.last_logged_state:
            self.get_logger().info(f'Palm state: {state} ({hl.STATE_NAMES[state]})')
            self.last_logged_state = state

        if self.publish_debug and self.img_pub.get_subscription_count() > 0:
            self.publish_debug_image(frame, pts, state, cx, cy, now)

    def publish_debug_image(self, frame, pts, state, cx, cy, stamp):
        img = frame.copy()
        h, w = img.shape[:2]
        if pts is not None:
            color = (0, 200, 0) if state == hl.OPEN else (0, 120, 255)
            for a, b in HAND_CONNECTIONS:
                cv2.line(img, tuple(map(int, pts[a])), tuple(map(int, pts[b])), color, 2)
            for p in pts:
                cv2.circle(img, tuple(map(int, p)), 3, (255, 255, 255), -1)
            cv2.circle(img, (int(cx * w), int(cy * h)), 8, (0, 0, 255), -1)
        cv2.putText(img, f'{state}: {hl.STATE_NAMES[state]}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)

        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera_image'
        msg.height, msg.width = h, w
        msg.encoding = 'bgr8'
        msg.step = w * 3
        msg.data = img.tobytes()
        self.img_pub.publish(msg)

    def destroy_node(self):
        self.reader.stop()
        self.landmarker.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PalmDetector()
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

"""手势判断逻辑（纯 Python，不依赖 ROS，方便单独测试）。

MediaPipe 给出每只手 21 个关键点（landmarks），编号:
    0 手腕
    5-8   食指 (5 根部 MCP, 6 PIP 第二关节, 8 指尖)
    9-12  中指
    13-16 无名指
    17-20 小指
"""
import math
from collections import Counter, deque

NO_HAND = 0
OPEN = 1
FIST = 2
STATE_NAMES = {NO_HAND: 'no hand', OPEN: 'open palm', FIST: 'fist'}

# (PIP 关节, 指尖) —— 不用大拇指，它的方向变化太大，不可靠
FINGERS = [(6, 8), (10, 12), (14, 16), (18, 20)]
PALM_POINTS = [0, 5, 9, 13, 17]


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def to_pixels(landmarks, width, height):
    """归一化坐标 (0~1) -> 像素坐标。避免图像宽高比导致的变形。"""
    return [(lm[0] * width, lm[1] * height) for lm in landmarks]


def count_extended_fingers(pts):
    """手指伸直时，指尖离手腕比第二关节远；弯曲握拳时，指尖反而更近。"""
    wrist = pts[0]
    count = 0
    for pip, tip in FINGERS:
        if _dist(pts[tip], wrist) > _dist(pts[pip], wrist) * 1.05:
            count += 1
    return count


def classify(pts):
    """返回 OPEN / FIST；介于中间（2 根手指伸直）时返回 None 表示不确定。"""
    n = count_extended_fingers(pts)
    if n >= 3:
        return OPEN
    if n <= 1:
        return FIST
    return None


def palm_center(landmarks):
    """手掌中心（归一化坐标 0~1）：手腕和四个指根的平均位置。"""
    xs = [landmarks[i][0] for i in PALM_POINTS]
    ys = [landmarks[i][1] for i in PALM_POINTS]
    return sum(xs) / len(xs), sum(ys) / len(ys)


def palm_size(landmarks):
    """手腕到中指根部的距离（归一化），手离摄像头越近越大。"""
    return _dist(landmarks[0], landmarks[9])


class StateFilter:
    """对最近几帧做多数投票，防止手势在两种状态间来回跳。"""

    def __init__(self, window=5):
        self._hist = deque(maxlen=window)
        self.state = NO_HAND

    def update(self, raw):
        if raw is None:          # 不确定：保持上一个状态
            return self.state
        self._hist.append(raw)
        value, votes = Counter(self._hist).most_common(1)[0]
        if votes > len(self._hist) // 2:
            self.state = value
        return self.state

    def reset(self):
        self._hist.clear()
        self.state = NO_HAND

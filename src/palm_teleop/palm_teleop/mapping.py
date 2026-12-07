"""把手的状态和位置换算成机械臂 TCP 的运动（纯 Python，方便单独测试）。

默认模式 follow（跟随）—— TCP 跟着手走:
    张开手掌: 手相对“起点”移动多少，TCP 就在 XY 平面相对它的起点移动多少（按比例）
    握拳:     XY 锁住，拳头上下移动多少，TCP 就在 Z 方向移动多少
    没有手:   停住；手再出现时重新记录起点（像把鼠标拿起来再放下）
每次手势改变（出现 / 张开 <-> 握拳）都会重新记录起点，所以切换时不会突然跳动。

备选模式 joystick（摇杆）:
    手偏离画面中心 -> TCP 朝那个方向以一定速度移动，偏得越远越快
"""
import math
from dataclasses import dataclass

NO_HAND, OPEN, FIST = 0, 1, 2


@dataclass
class MappingConfig:
    # 共用
    max_linear_speed: float = 0.10  # XY 最大速度 [m/s]
    max_z_speed: float = 0.08       # Z 最大速度 [m/s]
    swap_xy: bool = False           # 交换机器人 X/Y
    invert_x: bool = False          # 机器人 X 方向反过来
    invert_y: bool = False          # 机器人 Y 方向反过来
    invert_z: bool = False          # 机器人 Z 方向反过来
    # follow 模式
    scale_xy: float = 0.5           # 手横穿整个画面 = TCP 移动多少米
    scale_z: float = 0.4            # 拳头从画面顶到底 = TCP 移动多少米
    gain: float = 2.0               # 追目标的快慢 [1/s]
    tolerance: float = 0.002        # 离目标小于这个距离 [m] 就认为到了
    # joystick 模式
    deadzone: float = 0.08


def hand_dir_to_robot(right, up, cfg):
    """手的方向（右、上）-> 机器人 base_link 的 (x, y)。
    默认: 手往上 -> +X，手往右 -> -Y（可用 swap/invert 参数调整）。"""
    x, y = up, -right
    if cfg.swap_xy:
        x, y = y, x
    if cfg.invert_x:
        x = -x
    if cfg.invert_y:
        y = -y
    return x, y


def _clip_norm(vec, limit):
    n = math.sqrt(sum(v * v for v in vec))
    if n > limit > 0:
        return tuple(v * limit / n for v in vec)
    return tuple(vec)


# ---------------------------------------------------------------- follow 模式
def follow_target(state, hand, hand_ref, tcp_ref, cfg):
    """根据手相对起点的位移，算出 TCP 目标位置 (x, y, z)。

    hand / hand_ref: 手掌中心 (cx, cy)，0~1，画面已镜像（手往右 cx 变大，往上 cy 变小）
    tcp_ref:         记录起点时 TCP 的位置 (x, y, z)，base_link 坐标系
    """
    right = hand[0] - hand_ref[0]
    up = hand_ref[1] - hand[1]
    x0, y0, z0 = tcp_ref
    if state == OPEN:
        dx, dy = hand_dir_to_robot(right * cfg.scale_xy, up * cfg.scale_xy, cfg)
        return x0 + dx, y0 + dy, z0
    if state == FIST:
        dz = up * cfg.scale_z
        return x0, y0, z0 + (-dz if cfg.invert_z else dz)
    return tcp_ref


def follow_velocity(target, current, cfg):
    """简单的 P 控制：速度 = gain × (目标 - 当前)，并限制最大速度。"""
    err = [t - c for t, c in zip(target, current)]
    if math.sqrt(sum(e * e for e in err)) < cfg.tolerance:
        return 0.0, 0.0, 0.0
    vx, vy = _clip_norm((cfg.gain * err[0], cfg.gain * err[1]), cfg.max_linear_speed)
    vz = max(-cfg.max_z_speed, min(cfg.max_z_speed, cfg.gain * err[2]))
    return vx, vy, vz


# -------------------------------------------------------------- joystick 模式
def axis_value(offset, deadzone):
    """offset 是相对画面中心的偏移 (-0.5 ~ 0.5)，返回 -1 ~ 1，死区内为 0。"""
    mag = abs(offset)
    if mag <= deadzone:
        return 0.0
    v = min((mag - deadzone) / (0.5 - deadzone), 1.0)
    return v if offset > 0 else -v


def joystick_velocity(state, hand, cfg):
    if state not in (OPEN, FIST) or hand is None:
        return 0.0, 0.0, 0.0
    right = axis_value(hand[0] - 0.5, cfg.deadzone)
    up = axis_value(0.5 - hand[1], cfg.deadzone)
    if state == FIST:
        vz = up * cfg.max_z_speed
        return 0.0, 0.0, (-vz if cfg.invert_z else vz)
    vx, vy = hand_dir_to_robot(right, up, cfg)
    return vx * cfg.max_linear_speed, vy * cfg.max_linear_speed, 0.0


class Smoother:
    """一阶低通滤波，去掉手部检测的抖动。"""

    def __init__(self, alpha=0.4, size=2):
        self.alpha = alpha
        self.size = size
        self.value = None

    def reset(self, value=None):
        self.value = None if value is None else tuple(value)

    def update(self, target):
        if self.value is None:
            self.value = tuple(target)
        else:
            a = self.alpha
            self.value = tuple(a * t + (1 - a) * v for t, v in zip(target, self.value))
        return self.value

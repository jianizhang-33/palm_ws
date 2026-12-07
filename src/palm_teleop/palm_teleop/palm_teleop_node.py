"""palm_teleop 节点：读取 palm_detector 的输出，让仿真里 UR 机械臂的 TCP 跟着手移动。

订阅:
    /palm/state      std_msgs/Int32             0 没有手, 1 张开, 2 握拳
    /palm/position   geometry_msgs/PointStamped 手掌中心 (0~1)
    TF  base_link -> tool0                      TCP 当前位置
发布:
    /servo_node/delta_twist_cmds  geometry_msgs/TwistStamped  TCP 速度指令 (MoveIt Servo)
    /palm_teleop/mode             std_msgs/String             当前模式
启动流程（仅限仿真）:
    1. 停止 MoveIt Servo（/servo_node/stop_servo）
    2. 把机械臂直接摆到准备姿势（/forward_position_controller/commands），远离奇异点
    3. 重新启动 Servo（/servo_node/start_servo），这样 Servo 以新姿势为起点
    4. 开始手势控制
    之后随时可以运行  ros2 service call /palm_teleop/go_ready std_srvs/srv/Trigger  回到准备姿势。
    ⚠ 第 2 步是“瞬移”，只能在模拟硬件上用，真机上必须关掉 (go_ready_on_start:=false)。

参数 control_mode:
    follow   (默认) TCP 跟着手走：手移动多少，TCP 移动多少（按 scale_xy / scale_z 缩放）
    joystick        摇杆：手偏离画面中心，TCP 就朝那个方向以一定速度移动
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PointStamped, TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Int32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from palm_teleop import mapping as mp
from palm_teleop.mapping import FIST, NO_HAND, OPEN

MODE_NAMES = {NO_HAND: 'HOLD (no hand)', OPEN: 'XY (open palm)', FIST: 'Z (fist)'}


class PalmTeleop(Node):
    def __init__(self):
        super().__init__('palm_teleop')
        defaults = {
            'control_mode': 'follow',
            'twist_topic': '/servo_node/delta_twist_cmds',
            'start_servo_service': '/servo_node/start_servo',
            'base_frame': 'base_link',
            'tcp_frame': 'tool0',
            'rate': 30.0,
            'input_timeout': 0.5,      # 超过这么久没收到手的信息 -> 停住
            'hand_smoothing': 0.4,     # 0~1，越小越平滑（反应越慢）
            'stop_servo_service': '/servo_node/stop_servo',
            'go_ready_on_start': True,
            'ready_command_topic': '/forward_position_controller/commands',
            # 准备姿势（弧度）: 大臂朝上，小臂水平向前，手腕朝下
            'ready_joints': [0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        cfg = mp.MappingConfig()
        for k in cfg.__dataclass_fields__:
            self.declare_parameter(k, getattr(cfg, k))
            setattr(cfg, k, type(getattr(cfg, k))(self.get_parameter(k).value))
        self.cfg = cfg

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.mode = g('control_mode')
        if self.mode not in ('follow', 'joystick'):
            raise ValueError("control_mode must be 'follow' or 'joystick'")
        self.base_frame, self.tcp_frame = g('base_frame'), g('tcp_frame')
        self.timeout = float(g('input_timeout'))
        self.hand_filter = mp.Smoother(float(g('hand_smoothing')))

        self.state = NO_HAND
        self.hand = None             # 滤波后的手掌中心 (cx, cy)
        self.last_input = 0.0
        self.active_state = None     # 上一次循环的状态，用来判断手势是否改变
        self.hand_ref = None         # 起点：手的位置
        self.tcp_ref = None          # 起点：TCP 的位置

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Int32, 'palm/state', self.on_state, 10)
        self.create_subscription(PointStamped, 'palm/position', self.on_position, 10)
        self.twist_pub = self.create_publisher(TwistStamped, g('twist_topic'), 10)
        self.mode_pub = self.create_publisher(String, 'palm_teleop/mode', 10)

        # ---- 启动流程: stop servo -> 摆准备姿势 -> start servo -> running ----
        self.start_client = self.create_client(Trigger, g('start_servo_service'))
        self.stop_client = self.create_client(Trigger, g('stop_servo_service'))
        self.ready_pub = self.create_publisher(Float64MultiArray, g('ready_command_topic'), 10)
        self.ready_joints = [float(v) for v in g('ready_joints')]
        self.joint_pos = {}
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.create_service(Trigger, 'palm_teleop/go_ready', self.on_go_ready)
        self.phase = 'stop_servo' if g('go_ready_on_start') else 'start_servo'
        self.phase_t0 = time.monotonic()
        self.future = None
        self.create_timer(0.1, self.startup_step)
        self.create_timer(1.0 / float(g('rate')), self.on_timer)
        self.get_logger().info(
            f'palm_teleop started in "{self.mode}" mode, moving {self.tcp_frame} '
            f'in {self.base_frame}, commands -> {g("twist_topic")}')

    # ---------- 输入 ----------
    def on_state(self, msg):
        self.state = msg.data
        self.last_input = time.monotonic()

    def on_position(self, msg):
        self.hand = self.hand_filter.update((msg.point.x, msg.point.y))
        self.last_input = time.monotonic()

    def current_tcp(self):
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, self.tcp_frame, Time())
        except Exception as e:
            self.get_logger().warning(
                f'No TF {self.base_frame} -> {self.tcp_frame} yet ({type(e).__name__}). '
                'Is the simulation running?', throttle_duration_sec=5.0)
            return None
        p = t.transform.translation
        return p.x, p.y, p.z

    # ---------- 启动流程 ----------
    JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
              'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

    def on_joint_states(self, msg):
        for name, pos in zip(msg.name, msg.position):
            for j in self.JOINTS:
                if name.endswith(j):
                    self.joint_pos[j] = pos

    def on_go_ready(self, request, response):
        self.set_phase('stop_servo')
        response.success = True
        response.message = 'Going to the ready pose'
        return response

    def set_phase(self, phase):
        self.phase = phase
        self.phase_t0 = time.monotonic()
        self.future = None
        if phase == 'running':
            self.active_state = None     # 机械臂可能刚被移动过：重新记录起点
            self.get_logger().info('Hand control is ON.')
        else:
            self.get_logger().info(f'Startup: {phase}')

    def call(self, client, name, next_phase):
        """异步调用 Trigger 服务；成功后进入 next_phase。"""
        if self.future is None:
            if not client.service_is_ready():
                self.get_logger().info(f'Waiting for {client.srv_name} '
                                       '(is the simulation running?)...',
                                       throttle_duration_sec=5.0)
                return
            self.future = client.call_async(Trigger.Request())
            return
        if not self.future.done():
            return
        res = self.future.result()
        self.future = None
        if res is not None and res.success:
            self.get_logger().info(f'{name}: ok')
            self.set_phase(next_phase)
        else:
            self.get_logger().warning(f'{name} failed: {getattr(res, "message", "")} -- retrying')

    def ready_reached(self):
        if len(self.joint_pos) < 6:
            return False
        return all(abs(self.joint_pos[j] - r) < 0.02
                   for j, r in zip(self.JOINTS, self.ready_joints))

    def startup_step(self):
        if self.phase == 'stop_servo':
            self.call(self.stop_client, 'Stop servo', 'go_ready')
        elif self.phase == 'go_ready':
            self.ready_pub.publish(Float64MultiArray(data=self.ready_joints))
            if self.ready_reached():
                self.get_logger().info('Ready pose reached.')
                self.set_phase('start_servo')
            elif time.monotonic() - self.phase_t0 > 10.0:
                self.get_logger().warning(
                    'Ready pose not reached after 10 s (is forward_position_controller active?). '
                    'Starting servo anyway.')
                self.set_phase('start_servo')
        elif self.phase == 'start_servo':
            self.call(self.start_client, 'Start servo', 'running')

    # ---------- 主循环 ----------
    def on_timer(self):
        if self.phase != 'running':
            return                       # 启动流程还没结束：不发指令
        state = self.state
        if time.monotonic() - self.last_input > self.timeout or self.hand is None:
            state = NO_HAND   # 检测节点没在发消息：安全起见停住

        if state != self.active_state:          # 手势改变 -> 重新记录起点
            self.hand_ref = self.tcp_ref = None
            if state == NO_HAND:
                self.hand_filter.reset()
                self.hand = None
            self.get_logger().info(f'Mode: {MODE_NAMES.get(state, state)}')
            self.mode_pub.publish(String(data=MODE_NAMES.get(state, str(state))))
            self.active_state = state

        vel = (0.0, 0.0, 0.0)
        if state in (OPEN, FIST):
            if self.mode == 'joystick':
                vel = mp.joystick_velocity(state, self.hand, self.cfg)
            else:
                tcp = self.current_tcp()
                if tcp is not None:
                    if self.tcp_ref is None:
                        self.hand_ref, self.tcp_ref = self.hand, tcp
                    target = mp.follow_target(state, self.hand, self.hand_ref,
                                              self.tcp_ref, self.cfg)
                    vel = mp.follow_velocity(target, tcp, self.cfg)
        self.publish_twist(vel)

    def publish_twist(self, vel):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = (float(v) for v in vel)
        self.twist_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PalmTeleop()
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

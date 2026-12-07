"""一次启动手势检测 + 机械臂控制。

用法:
    ros2 launch palm_teleop palm_control.launch.py
    ros2 launch palm_teleop palm_control.launch.py scale_xy:=0.8 invert_y:=true
    ros2 launch palm_teleop palm_control.launch.py control_mode:=joystick
（仿真需要另外启动，见 README）
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = {
    'control_mode': ('follow', str),
    'go_ready_on_start': ('true', bool),
    'tcp_frame': ('tool0', str),
    'scale_xy': ('0.5', float),
    'scale_z': ('0.4', float),
    'gain': ('2.0', float),
    'max_linear_speed': ('0.10', float),
    'max_z_speed': ('0.08', float),
    'deadzone': ('0.08', float),
    'swap_xy': ('false', bool),
    'invert_x': ('false', bool),
    'invert_y': ('false', bool),
    'invert_z': ('false', bool),
}


def generate_launch_description():
    declared = [DeclareLaunchArgument(k, default_value=v[0]) for k, v in ARGS.items()]
    teleop_params = {k: ParameterValue(LaunchConfiguration(k), value_type=v[1])
                     for k, v in ARGS.items()}
    return LaunchDescription(declared + [
        Node(package='palm_detector', executable='palm_detector_node',
             name='palm_detector', output='screen'),
        Node(package='palm_teleop', executable='palm_teleop_node',
             name='palm_teleop', output='screen', parameters=[teleop_params]),
    ])

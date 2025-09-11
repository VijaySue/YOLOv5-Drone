"""无人机目标检测与PX4控制系统配置模块"""

import os
import json

# 默认配置
DEFAULT_CONFIG = {
    # PX4连接配置
    'connection_url_serial_linux': 'serial:///dev/ttyACM0:921600',  # 高速串口连接，波特率921600
    
    # 目标跟踪
    'image_width': 1920,
    'image_height': 1080,
    'target_lost_timeout': 1.0,
    
    # 相机配置参数
    'camera_fov_horizontal': 62.0,    # 相机水平视场角，单位度
    'camera_fov_vertical': 49.0,      # 相机垂直视场角，单位度
    'camera_tilt_angle': 0.0,         # 相机俯仰安装角度，单位度，正值为向下倾斜
    
    # 固定翼飞机控制配置
    'target_classes': ['cell phone'],
    
    # 目标跟踪角速度控制参数
    'tracking_max_roll_rate': 45.0,   # 跟踪时最大横滚角速度，单位度每秒
    'tracking_max_pitch_rate': 30.0,  # 跟踪时最大俯仰角速度，单位度每秒
    'tracking_max_yaw_rate': 20.0,    # 跟踪时最大偏航角速度，单位度每秒
    'roll_rate_gain': 1.0,            # 横滚角速度增益
    'pitch_rate_gain': 1.0,           # 俯仰角速度增益
    'yaw_rate_gain': 1.0,             # 偏航角速度增益
    'default_thrust': 1.0,            # 默认推力，范围0到1
    
    # 目标选择策略
    'target_selection': 'nearest',  # 可选值：nearest, largest, center, confidence
    
    # 检测话题
    'detection_topic': '/hobot_dnn_detection',
    
    # 系统配置
    'debug': False,
    'control_loop_frequency': 20.0,  # 控制循环频率，单位赫兹
    'emergency_thrust': 1.0,         # 紧急情况下的推力值
}

# 系统配置副本
import copy
SYSTEM_CONFIG = copy.deepcopy(DEFAULT_CONFIG)

def load_config(config_file=None):
    """加载配置文件"""
    config = copy.deepcopy(DEFAULT_CONFIG)
    
    if config_file and os.path.exists(config_file):
        try:
            with open(config_file, 'r') as f:
                user_config = json.load(f)
                config.update(user_config)
        except (json.JSONDecodeError, IOError):
            pass  # 配置文件读取失败时使用默认配置
    
    return config

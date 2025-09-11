"""无人机目标检测与PX4控制系统配置模块"""

import os
import json

# 默认配置
DEFAULT_CONFIG = {
    # PX4连接 (仅支持Linux串口)
    'mavsdk_server_address': 'localhost',
    'mavsdk_server_port': 50051,
    'connection_url_serial_linux': 'serial:///dev/ttyACM0:115200',
    
    # 目标跟踪
    'image_width': 1920,
    'image_height': 1080,
    'target_lost_timeout': 1.0,
    
    # 相机配置参数
    'camera_fov_horizontal': 62.0,    # 相机水平视场角 (度) - 基于对角线77°和4:3比例计算
    'camera_fov_vertical': 49.0,      # 相机垂直视场角 (度) - 基于对角线77°和4:3比例计算
    'camera_tilt_angle': 0.0,         # 相机俯仰安装角度 (度，正值为向下倾斜，如底部安装向下30度)
    'camera_position': 'bottom',      # 相机安装位置描述 ('bottom', 'front', 'nose')
    
    # 固定翼飞机控制配置
    'target_classes': ['person', 'pedestrian', 'car', 'bicycle', 'motorcycle', 'bus', 'truck', 'animal'],
    
    # 固定翼角速度参数
    'max_yaw_rate': 30.0,  # 最大偏航角速度 度/秒
    'max_pitch_rate': 25.0,  # 最大俯仰角速度 度/秒
    'max_roll_rate': 45.0,  # 最大横滚角速度 度/秒
    
    # 目标跟踪角速度控制参数
    'tracking_max_roll_rate': 45.0,   # 跟踪时最大横滚角速度 度/秒
    'tracking_max_pitch_rate': 30.0,  # 跟踪时最大俯仰角速度 度/秒
    'tracking_max_yaw_rate': 20.0,    # 跟踪时最大偏航角速度 度/秒
    'roll_rate_gain': 1.0,            # 横滚角速度增益
    'pitch_rate_gain': 1.0,           # 俯仰角速度增益
    'yaw_rate_gain': 1.0,             # 偏航角速度增益
    'default_thrust': 0.1,           # 默认推力 (0-1)
    
    # 目标选择策略
    'target_selection': 'nearest',  # 'nearest', 'largest', 'center', 'confidence'
    
    # 检测话题
    'detection_topic': '/hobot_dnn_detection',
    
    # 系统配置
    'debug': False,
    'control_loop_frequency': 50.0,  # 控制循环频率 Hz (提高到50Hz) (0.02s = 50Hz)
    'detection_check_interval': 10.0,  # 检测状态检查间隔 秒
    'emergency_thrust': 0.6,  # 紧急情况下的推力值
}

# 系统配置 - 创建独立的配置副本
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
            pass  # 使用默认配置
    
    return config

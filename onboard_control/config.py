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
    'image_width': 640,
    'image_height': 480,
    'camera_fov_degrees': 50.0,
    'target_lost_timeout': 1.0,
    'control_interval': 0.1,
    
    # 固定翼飞机控制配置
    'target_classes': ['person', 'pedestrian', 'car', 'bicycle', 'motorcycle', 'bus', 'truck', 'animal'],
    'aircraft_type': 'fixed_wing',  # 固定翼飞机
    
    # 固定翼速度参数
    'forward_speed': 15.0,  # 巡航速度 m/s
    'min_cruise_speed': 12.0,  # 最小巡航速度，保持升力
    'max_cruise_speed': 20.0,  # 最大巡航速度
    
    # 固定翼角速度参数
    'max_yaw_rate': 30.0,  # 最大偏航率 度/秒
    'max_pitch_rate': 25.0,  # 最大俯仰角速率 度/秒
    'max_roll_angle': 45.0,  # 最大滚转角 度
    
    # 目标选择策略
    'target_selection': 'nearest',  # 'nearest', 'largest', 'center', 'confidence'
    

    
    # 系统配置
    'debug': False,
    'inference_interval': 3,
}

# 配置组 - 直接引用DEFAULT_CONFIG中的值
PX4_CONFIG = DEFAULT_CONFIG
TRACKING_CONFIG = DEFAULT_CONFIG
ATTACK_CONFIG = dict(DEFAULT_CONFIG, auto_attack=True)
SYSTEM_CONFIG = DEFAULT_CONFIG

def load_config(config_file=None):
    """加载配置文件"""
    config = DEFAULT_CONFIG.copy()
    
    if config_file and os.path.exists(config_file):
        try:
            with open(config_file, 'r') as f:
                user_config = json.load(f)
                config.update(user_config)
        except Exception:
            pass
    
    return config

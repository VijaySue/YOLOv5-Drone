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
    
    # 攻击配置
    'target_classes': ['person', 'pedestrian', 'car', 'bicycle', 'motorcycle', 'bus', 'truck', 'animal'],  # 添加更多目标类别，包括pedestrian
    'forward_speed': 10.0,
    'max_lateral_speed': 5.0,
    'max_vertical_speed': 3.0,
    'max_yaw_rate': 45.0,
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

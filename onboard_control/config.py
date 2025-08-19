"""
无人机目标检测与PX4控制系统配置模块

此模块提供系统配置的加载和管理功能，包括PX4连接配置、
目标跟踪配置、攻击配置和系统配置等。
"""

import os
import json

# 默认配置
DEFAULT_CONFIG = {
    # PX4连接
    'mavsdk_server_address': 'localhost',
    'mavsdk_server_port': 50051,
    'connection_url_serial_linux': 'serial:///dev/ttyACM0:115200',
    'connection_url_serial_windows': 'serial://COM3:115200',
    'connection_url_udp': 'udp://172.21.134.227:14540',
    
    # 目标跟踪
    'image_width': 640,
    'image_height': 480,
    'camera_fov_degrees': 50.0,
    'target_lost_timeout': 1.0,
    'control_interval': 0.1,
    
    # 攻击配置
    'target_classes': ['person'],
    'forward_speed': 10.0,
    'max_lateral_speed': 5.0,
    'max_vertical_speed': 3.0,
    'max_yaw_rate': 45.0,
    'target_selection': 'nearest',
    
    # 系统配置
    'debug': False,
    'inference_interval': 3,
}

# 为了兼容onboard_drone_control.py中的导入
PX4_CONFIG = {
    'mavsdk_server_address': DEFAULT_CONFIG['mavsdk_server_address'],
    'mavsdk_server_port': DEFAULT_CONFIG['mavsdk_server_port'],
    'connection_url_serial_linux': DEFAULT_CONFIG['connection_url_serial_linux'],
    'connection_url_serial_windows': DEFAULT_CONFIG['connection_url_serial_windows'],
    'connection_url_udp': DEFAULT_CONFIG['connection_url_udp'],
}

TRACKING_CONFIG = {
    'image_width': DEFAULT_CONFIG['image_width'],
    'image_height': DEFAULT_CONFIG['image_height'],
    'camera_fov_degrees': DEFAULT_CONFIG['camera_fov_degrees'],
    'target_lost_timeout': DEFAULT_CONFIG['target_lost_timeout'],
}

ATTACK_CONFIG = {
    'target_classes': DEFAULT_CONFIG['target_classes'],
    'forward_speed': DEFAULT_CONFIG['forward_speed'],
    'max_lateral_speed': DEFAULT_CONFIG['max_lateral_speed'],
    'max_vertical_speed': DEFAULT_CONFIG['max_vertical_speed'],
    'max_yaw_rate': DEFAULT_CONFIG['max_yaw_rate'],
    'target_selection': DEFAULT_CONFIG['target_selection'],
    'auto_attack': True,
}

SYSTEM_CONFIG = {
    'debug': DEFAULT_CONFIG['debug'],
    'inference_interval': DEFAULT_CONFIG['inference_interval'],
}

def load_config(config_file=None):
    """
    加载配置文件
    
    Args:
        config_file: 配置文件路径，如果为None则使用默认配置
        
    Returns:
        dict: 配置字典
    """
    config = DEFAULT_CONFIG.copy()
    
    # 如果指定了配置文件，尝试加载
    if config_file and os.path.exists(config_file):
        try:
            with open(config_file, 'r') as f:
                user_config = json.load(f)
                config.update(user_config)
        except Exception:
            pass
    
    return config
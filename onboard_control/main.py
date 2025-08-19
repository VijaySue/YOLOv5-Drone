"""
无人机目标检测与PX4控制系统 - 启动脚本

此脚本是系统的入口点，负责初始化系统并启动各个模块。
默认使用串口连接PX4飞控，并自动启动目标检测和跟踪控制。
"""

import os
import sys
import rclpy
import platform

# 导入模块
from config import load_config
from px4_connector import PX4Connector
from drone_controller import DroneController

def main():
    """主函数 - 直接启动系统"""
    # 加载配置
    config = load_config()
    
    # 创建PX4连接器
    px4_connector = PX4Connector(config)
    
    # 使用串口连接 (默认)
    if platform.system() == "Windows":
        # Windows系统默认使用COM3
        px4_connector.set_connection_url('serial', 'COM3')
    else:
        # Linux系统默认使用/dev/ttyACM0
        px4_connector.set_connection_url('serial', '/dev/ttyACM0')
    
    # 启动MAVSDK服务器
    px4_connector.start_mavsdk_server()
    
    try:
        # 初始化ROS2
        rclpy.init()
        
        # 创建无人机控制器
        controller = DroneController(config, px4_connector)
        
        # 运行控制器
        rclpy.spin(controller)
        
    except KeyboardInterrupt:
        pass
    finally:
        # 清理资源
        if 'controller' in locals():
            controller.shutdown()
            controller.destroy_node()
        
        # 关闭ROS2
        if rclpy.ok():
            rclpy.shutdown()
        
        # 关闭MAVSDK服务器
        px4_connector.stop_mavsdk_server()

if __name__ == "__main__":
    main()
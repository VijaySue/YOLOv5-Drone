"""无人机目标检测与PX4控制系统启动脚本"""

import rclpy
from config import load_config
from px4_connector import PX4Connector
from drone_controller import DroneController

def main():
    """启动无人机控制系统"""
    config = load_config()
    px4 = PX4Connector(config)
    
    # 设置串口连接URL (仅支持Linux)
    device = '/dev/ttyACM0'
    px4.set_connection_url('serial', device)
    px4.start_mavsdk_server()
    
    try:
        rclpy.init()
        controller = DroneController(config, px4)
        rclpy.spin(controller)
    except KeyboardInterrupt:
        print("用户中断，正在关闭系统...")
    finally:
        if 'controller' in locals():
            controller.shutdown()
            controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        px4.stop_mavsdk_server()

if __name__ == "__main__":
    main()

"""无人机目标检测与PX4控制系统启动脚本"""

import rclpy
import logging
import signal
import sys
from config import load_config
from px4_connector import PX4Connector
from drone_system import DroneController

def create_signal_handler(controller):
    """创建信号处理函数"""
    def signal_handler(signum, frame):
        logging.info(f"收到信号 {signum}，正在关闭系统...")
        if controller:
            controller.shutdown()
            controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0)
    return signal_handler

def main():
    """启动无人机控制系统"""
    config = load_config()
    
    # 配置日志
    log_level = logging.DEBUG if config.get('debug', False) else logging.INFO
    logging.basicConfig(
        level=log_level, 
        format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
    )
    
    logging.info("启动无人机控制系统...")
    
    # 创建PX4连接器
    px4 = PX4Connector(config)
    
    # 设置串口连接URL (使用配置文件中的高波特率)
    connection_url = config['connection_url_serial_linux']
    px4.set_connection_url_direct(connection_url)
    
    controller = None
    
    try:
        # 初始化ROS2
        rclpy.init()
        
        # 创建控制器
        controller = DroneController(config, px4)
        
        # 设置信号处理
        handler = create_signal_handler(controller)
        signal.signal(signal.SIGINT, handler)
        signal.signal(signal.SIGTERM, handler)
        
        logging.info("系统启动完成，开始运行...")
        
        # 运行主循环
        rclpy.spin(controller)
        
    except KeyboardInterrupt:
        logging.info("用户中断，正在关闭系统...")
    except Exception as e:
        logging.error(f"系统运行出错: {e}")
    finally:
        # 清理资源
        if controller:
            try:
                controller.shutdown()
                controller.destroy_node()
            except Exception as e:
                logging.error(f"关闭控制器时出错: {e}")
        
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception as e:
                logging.error(f"关闭ROS2时出错: {e}")
        
        logging.info("系统已关闭")

if __name__ == "__main__":
    main()

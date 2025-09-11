"""无人机控制器模块 - 协调各个子模块的主控制器"""

import rclpy
from rclpy.node import Node
from ai_msgs.msg import PerceptionTargets

from config import SYSTEM_CONFIG
from px4_connector import PX4Connector
from target_detection import DetectionHandler
from flight_control import ControlManager

class DroneController(Node):
    """无人机控制器类 - 负责协调各个子模块"""
    
    def __init__(self, config=None, px4_connector=None):
        super().__init__('drone_controller')
        
        # 配置
        self.config = config or SYSTEM_CONFIG
        
        # 使用传入的PX4连接器或创建新的
        self.px4_connector = px4_connector if px4_connector else PX4Connector(config=self.config)
        
        # 初始化控制管理器
        self.control_manager = ControlManager(self.config, self.px4_connector)
        
        # 初始化检测处理器
        self.detection_handler = DetectionHandler(
            config=self.config,
            target_callback=self.control_manager.update_target
        )
        
        # 订阅目标检测话题
        self.detection_topic = self.config.get('detection_topic', '/hobot_dnn_detection')
        self.get_logger().info(f"订阅目标检测话题: {self.detection_topic}")
        
        # 创建订阅
        self.detection_sub = self.create_subscription(
            PerceptionTargets,
            self.detection_topic,
            self.detection_handler.process_detection_message,
            10
        )
        
        # 创建控制循环定时器
        control_interval = 1.0 / self.config['control_loop_frequency']
        self.control_timer = self.create_timer(control_interval, self.control_manager.execute_control_loop)

        # 创建检测状态检查定时器（降低频率）
        self.detection_check_timer = self.create_timer(
            self.config['detection_check_interval'], 
            self.check_detection_status
        )
        
        self.get_logger().info("无人机控制器初始化完成")

    def check_detection_status(self):
        """检查检测状态"""
        stats = self.detection_handler.get_detection_stats()
        if stats['target_lost']:
            self.get_logger().warn(f"⚠️ 目标丢失 {stats['time_since_last_detection']:.1f}s")

    def shutdown(self):
        """关闭控制器"""
        self.get_logger().info("正在关闭无人机控制器...")
        self.control_manager.shutdown()


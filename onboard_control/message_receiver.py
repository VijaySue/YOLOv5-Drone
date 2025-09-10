"""YOLO识别结果接收模块"""

import rclpy
from rclpy.node import Node
from ai_msgs.msg import PerceptionTargets

class DetectionSubscriber(Node):
    """YOLO识别结果接收类"""
    
    def __init__(self):
        """初始化节点并订阅检测结果话题"""
        super().__init__('dnn_result_subscriber')
        
        self.create_subscription(
            PerceptionTargets,
            '/hobot_dnn_detection',
            self.display_detection_results,
            10
        )
        self.get_logger().info("YOLO识别结果接收节点已启动，等待消息...")

    def display_detection_results(self, msg):
        """显示检测结果（调试用）"""
        target_count = len(msg.targets)
        self.get_logger().info(f"接收到检测消息，包含 {target_count} 个目标")
        
        if target_count == 0:
            return
            
        for i, target in enumerate(msg.targets):
            info = [f"目标 {i+1}:", f"  类型: {target.type}"]
            
            if hasattr(target, 'rois') and target.rois:
                bbox = target.rois[0].rect
                info.append(f"  位置: x={bbox.x_offset}, y={bbox.y_offset}, w={bbox.width}, h={bbox.height}")
                
                if hasattr(target, 'score'):
                    info.append(f"  置信度: {target.score:.2f}")
                    
            self.get_logger().info("\n".join(info))
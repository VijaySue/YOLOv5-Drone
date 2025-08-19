"""
YOLO识别结果接收模块 - 用于接收和显示YOLO识别结果

此模块提供一个独立的ROS2节点，用于接收和显示YOLO识别结果。
订阅'/hobot_dnn_detection'话题，接收PerceptionTargets类型的消息。
"""

import rclpy
from rclpy.node import Node
from ai_msgs.msg import PerceptionTargets  # 标准消息类型

class DetectionSubscriber(Node):
    """YOLO识别结果接收类"""
    
    def __init__(self):
        """初始化识别结果接收节点"""
        super().__init__('dnn_result_subscriber')
        
        # 订阅推理结果话题
        self.sub = self.create_subscription(
            PerceptionTargets,
            '/hobot_dnn_detection',
            self.detection_callback,
            10
        )
        print("YOLO识别结果接收节点已启动，等待消息...")

    def detection_callback(self, msg):
        """
        处理检测结果回调
        
        接收YOLO识别结果，提取目标信息并显示。
        
        Args:
            msg: PerceptionTargets消息，包含YOLO识别结果
        """
        # 直接输出接收到的消息内容
        print(f"接收到检测消息，包含 {len(msg.targets)} 个目标")
        
        # 遍历所有目标
        for i, target in enumerate(msg.targets):
            print(f"目标 {i+1}:")
            print(f"  类型: {target.type}")
            
            # 输出边界框信息
            if hasattr(target, 'rois') and len(target.rois) > 0:
                bbox = target.rois[0].rect
                print(f"  位置: x={bbox.x_offset}, y={bbox.y_offset}, w={bbox.width}, h={bbox.height}")
                
                # 如果有置信度分数，也输出
                if hasattr(target, 'score'):
                    print(f"  置信度: {target.score:.2f}")

def main():
    """主函数"""
    rclpy.init()
    node = DetectionSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("用户中断，退出程序")
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
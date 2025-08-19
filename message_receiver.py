import rclpy
from rclpy.node import Node
from ai_msgs.msg import PerceptionTargets  # 标准消息类型

class DetectionSubscriber(Node):
    def __init__(self):
        super().__init__('dnn_result_subscriber')
        # 订阅推理结果话题
        self.sub = self.create_subscription(
            PerceptionTargets,
            '/hobot_dnn_detection',
            self.detection_callback,
            10
        )

    def detection_callback(self, msg):
        # 直接输出接收到的消息内容
        self.get_logger().info(f"接收到检测消息，包含 {len(msg.targets)} 个目标")
        
        # 遍历所有目标
        for i, target in enumerate(msg.targets):
            self.get_logger().info(f"目标 {i+1}:")
            self.get_logger().info(f"  类型: {target.type}")
            
            # 输出所有可用属性
            for attr in dir(target):
                if not attr.startswith('_') and attr != 'DESCRIPTOR' and attr != 'rois':
                    try:
                        value = getattr(target, attr)
                        if not callable(value):
                            self.get_logger().info(f"  {attr}: {value}")
                    except:
                        pass
            
            # 输出边界框信息
            if hasattr(target, 'rois') and len(target.rois) > 0:
                bbox = target.rois[0].rect
                self.get_logger().info(f"  位置: x={bbox.x_offset}, y={bbox.y_offset}, w={bbox.width}, h={bbox.height}")

def main():
    rclpy.init()
    node = DetectionSubscriber()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
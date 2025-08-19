"""
板载无人机控制模块 - 负责目标检测和飞行控制的完整版实现

此模块提供无人机控制的完整功能，包括接收YOLO识别结果、选择最佳目标、
计算控制命令并发送到PX4飞控。相比简化版的drone_controller.py，
此模块包含更多的日志输出和功能。
"""

import rclpy
from rclpy.node import Node
from ai_msgs.msg import PerceptionTargets
import time
import threading
import numpy as np
import logging
import sys
import os

# 导入PX4控制和目标跟踪模块
from px4_connector import PX4Connector
from target_tracking import TargetTracker

# 导入配置文件
from config import PX4_CONFIG, TRACKING_CONFIG, ATTACK_CONFIG, SYSTEM_CONFIG

# 配置日志
log_level = logging.DEBUG if SYSTEM_CONFIG['debug'] else logging.INFO
logging.basicConfig(level=log_level, 
                    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s')
logger = logging.getLogger('OnboardDroneControl')

class OnboardDroneControl(Node):
    """板载无人机控制类 - 完整版实现"""
    
    def __init__(self):
        """初始化板载无人机控制器"""
        super().__init__('onboard_drone_control')
        
        # 初始化参数
        self.get_logger().info("🚀 启动板载无人机检测与PX4控制系统")
        
        # 创建PX4连接器
        self.px4 = PX4Connector(config=PX4_CONFIG)
        self.px4_connected = False
        
        # 初始化目标跟踪器
        self.image_width = TRACKING_CONFIG['image_width']
        self.image_height = TRACKING_CONFIG['image_height']
        self.fov_degrees = TRACKING_CONFIG['camera_fov_degrees']
        self.tracker = TargetTracker(
            image_width=self.image_width,
            image_height=self.image_height,
            fov_degrees=self.fov_degrees
        )
        
        # 目标检测相关变量
        self.detected_targets = []
        self.target_lock = threading.Lock()
        self.last_detection_time = time.time()
        self.detection_timeout = TRACKING_CONFIG['target_lost_timeout']
        
        # 攻击配置
        self.target_classes = ATTACK_CONFIG['target_classes']
        self.forward_speed = ATTACK_CONFIG['forward_speed']
        self.max_lateral_speed = ATTACK_CONFIG['max_lateral_speed']
        self.max_vertical_speed = ATTACK_CONFIG['max_vertical_speed']
        self.max_yaw_rate = ATTACK_CONFIG['max_yaw_rate']
        self.auto_attack = ATTACK_CONFIG['auto_attack']
        self.target_selection = ATTACK_CONFIG['target_selection']
        
        # 订阅YOLO检测结果
        self.detection_sub = self.create_subscription(
            PerceptionTargets,
            '/hobot_dnn_detection',  # 根据实际话题名称调整
            self.detection_callback,
            10
        )
        
        # 创建控制循环定时器 (50Hz)
        self.control_timer = self.create_timer(0.02, self.control_loop)
        
        # 尝试连接PX4
        self.connect_px4()
        
        self.get_logger().info(f"系统初始化完成，等待检测结果...")
        self.get_logger().info(f"攻击目标类型: {', '.join(self.target_classes)}")
        self.get_logger().info(f"飞行速度: {self.forward_speed} m/s")
        self.get_logger().info(f"目标选择策略: {self.target_selection}")

    def connect_px4(self):
        """连接到PX4飞控"""
        try:
            self.get_logger().info("正在连接PX4飞控...")
            self.px4_connected = self.px4.connect_px4()
            if self.px4_connected:
                self.get_logger().info("✅ PX4飞控连接成功")
            else:
                self.get_logger().error("❌ PX4飞控连接失败")
        except Exception as e:
            self.get_logger().error(f"❌ PX4飞控连接失败: {str(e)}")
            self.px4_connected = False

    def detection_callback(self, msg):
        """
        处理检测结果回调
        
        接收YOLO识别结果，提取目标信息并保存到目标列表中。
        
        Args:
            msg: PerceptionTargets消息，包含YOLO识别结果
        """
        with self.target_lock:
            self.detected_targets = []
            
            # 更新最后检测时间
            self.last_detection_time = time.time()
            
            # 处理检测到的目标
            if len(msg.targets) > 0:
                for target in msg.targets:
                    # 只处理指定类型的目标
                    if target.type in self.target_classes:
                        if hasattr(target, 'rois') and len(target.rois) > 0:
                            bbox = target.rois[0].rect
                            # 保存目标信息 [x, y, width, height, confidence, type]
                            # 注意：如果消息中没有confidence，可以设置为1.0
                            confidence = 1.0
                            if hasattr(target, 'score'):
                                confidence = target.score
                            
                            self.detected_targets.append([
                                bbox.x_offset, 
                                bbox.y_offset, 
                                bbox.width, 
                                bbox.height, 
                                confidence,
                                target.type
                            ])
                
                if self.detected_targets:
                    target_types = [t[5] for t in self.detected_targets]
                    self.get_logger().info(f"检测到 {len(self.detected_targets)} 个目标: {', '.join(target_types)}")
            else:
                if SYSTEM_CONFIG['debug']:
                    self.get_logger().info("未检测到目标")

    def select_target(self, targets):
        """
        根据选择策略选择最佳目标
        
        Args:
            targets: 目标列表，每个目标为[x, y, width, height, confidence, type]
            
        Returns:
            list: 最佳目标，格式为[x, y, width, height, confidence, type]
        """
        if not targets:
            return None
            
        if self.target_selection == 'nearest':
            # 选择最大的目标（假设最大的目标最近）
            return max(targets, key=lambda x: x[2] * x[3])
        elif self.target_selection == 'largest':
            # 选择最大的目标
            return max(targets, key=lambda x: x[2] * x[3])
        elif self.target_selection == 'center':
            # 选择最接近中心的目标
            center_x = self.image_width / 2
            center_y = self.image_height / 2
            return min(targets, key=lambda x: ((x[0] + x[2]/2) - center_x)**2 + ((x[1] + x[3]/2) - center_y)**2)
        else:
            # 默认选择置信度最高的目标
            return max(targets, key=lambda x: x[4])

    def control_loop(self):
        """
        主控制循环，根据检测结果控制无人机
        
        此方法定期执行，根据检测到的目标计算控制命令并发送到PX4飞控。
        如果没有检测到目标或目标丢失超时，则停止无人机移动。
        """
        if not self.px4_connected:
            # 如果PX4未连接，尝试重新连接
            if not self.px4.is_connected():
                self.connect_px4()
            return
        
        # 检查是否超时
        current_time = time.time()
        if current_time - self.last_detection_time > self.detection_timeout:
            # 超时，认为丢失目标
            with self.target_lock:
                if self.detected_targets:
                    self.detected_targets = []
                    self.get_logger().info("目标跟踪超时，停止控制")
                # 停止无人机移动
                if self.px4_connected:
                    self.send_velocity_command(0, 0, 0, 0)
            return
        
        # 处理检测到的目标
        with self.target_lock:
            if not self.detected_targets:
                # 没有检测到目标，停止无人机移动
                if self.px4_connected:
                    self.send_velocity_command(0, 0, 0, 0)
                return
            
            # 根据选择策略选择最佳目标
            best_target = self.select_target(self.detected_targets)
            if not best_target:
                return
                
            x, y, w, h, conf, target_type = best_target
            
            # 计算目标中心点
            target_center_x = x + w / 2
            target_center_y = y + h / 2
            
            # 使用目标跟踪器计算控制命令
            vx, vy, vz, yaw_rate = self.tracker.calculate_control_command(
                target_center_x, target_center_y, w, h
            )
            
            # 应用速度限制
            vx = self.forward_speed  # 使用配置的前向速度
            vy = max(min(vy, self.max_lateral_speed), -self.max_lateral_speed)
            vz = max(min(vz, self.max_vertical_speed), -self.max_vertical_speed)
            yaw_rate = max(min(yaw_rate, self.max_yaw_rate), -self.max_yaw_rate)
            
            # 发送控制命令到PX4
            if self.px4_connected:
                self.send_velocity_command(vx, vy, vz, yaw_rate)
                self.get_logger().info(f"攻击目标: {target_type} | 控制命令: vx={vx:.2f}, vy={vy:.2f}, vz={vz:.2f}, yaw_rate={yaw_rate:.2f}")

    def send_velocity_command(self, vx, vy, vz, yaw_rate):
        """
        发送速度控制命令到PX4
        
        Args:
            vx: 前向速度 (m/s)
            vy: 横向速度 (m/s)
            vz: 垂直速度 (m/s)
            yaw_rate: 偏航角速度 (deg/s)
        """
        # 这里需要实现异步调用PX4的set_velocity方法
        # 由于异步操作在ROS2节点中比较复杂，这里使用一个简单的线程来处理
        
        def send_command_task():
            import asyncio
            
            async def async_send_command():
                from mavsdk.offboard import VelocityBodyYawspeed
                
                # 获取无人机对象
                drone = self.px4.get_drone()
                if not drone:
                    self.get_logger().error("无人机对象为空，无法发送命令")
                    return
                
                try:
                    # 检查是否在Offboard模式
                    flight_mode = await drone.telemetry.flight_mode()
                    if flight_mode.name != "OFFBOARD":
                        # 尝试启动Offboard模式
                        await drone.offboard.set_velocity_body(
                            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
                        await drone.offboard.start()
                        self.get_logger().info("已启动Offboard模式")
                    
                    # 发送速度命令
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(vx, vy, vz, yaw_rate))
                    
                except Exception as e:
                    self.get_logger().error(f"发送命令失败: {e}")
            
            # 创建新的事件循环
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            loop.run_until_complete(async_send_command())
            loop.close()
        
        # 创建并启动线程
        command_thread = threading.Thread(target=send_command_task)
        command_thread.daemon = True
        command_thread.start()
    
    def shutdown(self):
        """关闭系统，停止无人机移动并清理资源"""
        self.get_logger().info("正在关闭系统...")
        # 停止无人机移动
        if self.px4_connected:
            self.send_velocity_command(0, 0, 0, 0)
            # 停止MAVSDK服务器
            self.px4.stop_mavsdk_server()
        self.get_logger().info("系统已关闭")

def main():
    """主函数"""
    rclpy.init()
    controller = OnboardDroneControl()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.shutdown()
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
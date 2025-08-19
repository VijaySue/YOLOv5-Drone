"""
无人机控制器模块 - 负责目标检测和飞行控制

此模块提供无人机控制功能，包括接收YOLO识别结果、选择最佳目标、
计算控制命令并发送到PX4飞控。支持通过飞控通道开关控制识别功能。
"""

import rclpy
from rclpy.node import Node
from ai_msgs.msg import PerceptionTargets
import time
import threading
import sys
import os

# 导入目标跟踪模块
from target_tracking import TargetTracker

class DroneController(Node):
    """无人机控制器类"""
    
    def __init__(self, config, px4_connector):
        """
        初始化无人机控制器
        
        Args:
            config: 配置字典，包含控制相关配置
            px4_connector: PX4连接器对象
        """
        super().__init__('drone_controller')
        
        self.config = config
        self.px4_connector = px4_connector
        
        # 初始化目标跟踪器
        self.tracker = TargetTracker(
            image_width=config['image_width'],
            image_height=config['image_height'],
            fov_degrees=config['camera_fov_degrees']
        )
        
        # 目标检测相关变量
        self.detected_targets = []
        self.target_lock = threading.Lock()
        self.last_detection_time = time.time()
        
        # 识别功能开关状态
        self.detection_enabled = True
        
        # 订阅YOLO检测结果
        self.detection_sub = self.create_subscription(
            PerceptionTargets,
            '/hobot_dnn_detection',  # 根据实际话题名称调整
            self.detection_callback,
            10
        )
        
        # 创建控制循环定时器 (50Hz)
        self.control_timer = self.create_timer(0.02, self.control_loop)
        
        # 创建通道状态检查定时器 (10Hz)
        self.channel_check_timer = self.create_timer(0.1, self.check_control_channels)
        
        # 尝试连接PX4
        self.px4_connected = self.px4_connector.connect_px4()
    
    def check_control_channels(self):
        """
        检查飞控通道状态，用于控制识别功能开关
        
        通过检查飞控辅助通道的状态来控制识别功能的开启和关闭。
        通常使用通道5作为识别功能开关，通道值>0.5表示开关打开。
        """
        if not self.px4_connected:
            return
            
        # 使用异步线程获取通道状态
        def get_channel_task():
            import asyncio
            
            async def async_get_channel():
                drone = self.px4_connector.get_drone()
                if not drone:
                    return
                
                try:
                    # 获取辅助通道状态 (通常是通道5-8)
                    # 这里假设使用通道5作为识别功能开关
                    # 通道值范围通常是[-1, 1]或[0, 1]
                    manual_control = await drone.telemetry.manual_control()
                    
                    # 获取辅助通道值 (假设使用辅助通道1，即通道5)
                    aux_value = manual_control.aux1
                    
                    # 根据通道值决定是否启用识别功能
                    # 通常通道值>0.5表示开关打开
                    new_state = aux_value > 0.5
                    
                    # 如果状态发生变化，更新识别功能状态
                    if new_state != self.detection_enabled:
                        self.detection_enabled = new_state
                        if self.detection_enabled:
                            self.get_logger().info("识别功能已开启")
                        else:
                            self.get_logger().info("识别功能已关闭")
                            # 清空目标列表
                            with self.target_lock:
                                self.detected_targets = []
                            # 停止无人机移动
                            self.send_velocity_command(0, 0, 0, 0)
                
                except Exception:
                    pass
            
            # 创建新的事件循环
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            loop.run_until_complete(async_get_channel())
            loop.close()
        
        # 创建并启动线程
        channel_thread = threading.Thread(target=get_channel_task)
        channel_thread.daemon = True
        channel_thread.start()
    
    def detection_callback(self, msg):
        """
        处理检测结果回调
        
        接收YOLO识别结果，提取目标信息并保存到目标列表中。
        
        Args:
            msg: PerceptionTargets消息，包含YOLO识别结果
        """
        # 如果识别功能关闭，则不处理检测结果
        if not self.detection_enabled:
            return
            
        with self.target_lock:
            self.detected_targets = []
            
            # 更新最后检测时间
            self.last_detection_time = time.time()
            
            # 处理检测到的目标
            if len(msg.targets) > 0:
                for target in msg.targets:
                    # 只处理指定类型的目标
                    if target.type in self.config['target_classes']:
                        if hasattr(target, 'rois') and len(target.rois) > 0:
                            bbox = target.rois[0].rect
                            # 保存目标信息 [x, y, width, height, confidence, type]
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
            
        if self.config['target_selection'] == 'nearest':
            # 选择最大的目标（假设最大的目标最近）
            return max(targets, key=lambda x: x[2] * x[3])
        elif self.config['target_selection'] == 'largest':
            # 选择最大的目标
            return max(targets, key=lambda x: x[2] * x[3])
        elif self.config['target_selection'] == 'center':
            # 选择最接近中心的目标
            center_x = self.config['image_width'] / 2
            center_y = self.config['image_height'] / 2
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
        # 如果识别功能关闭，则不进行控制
        if not self.detection_enabled:
            return
            
        if not self.px4_connected:
            # 如果PX4未连接，尝试重新连接
            if not self.px4_connector.is_connected():
                self.px4_connected = self.px4_connector.connect_px4()
            return
        
        # 检查是否超时
        current_time = time.time()
        if current_time - self.last_detection_time > self.config['target_lost_timeout']:
            # 超时，认为丢失目标
            with self.target_lock:
                if self.detected_targets:
                    self.detected_targets = []
                    # 停止无人机移动
                    self.send_velocity_command(0, 0, 0, 0)
            return
        
        # 处理检测到的目标
        with self.target_lock:
            if not self.detected_targets:
                # 没有检测到目标，停止无人机移动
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
            vx = self.config['forward_speed']  # 使用配置的前向速度
            vy = max(min(vy, self.config['max_lateral_speed']), -self.config['max_lateral_speed'])
            vz = max(min(vz, self.config['max_vertical_speed']), -self.config['max_vertical_speed'])
            yaw_rate = max(min(yaw_rate, self.config['max_yaw_rate']), -self.config['max_yaw_rate'])
            
            # 发送控制命令到PX4
            self.send_velocity_command(vx, vy, vz, yaw_rate)
    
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
                drone = self.px4_connector.get_drone()
                if not drone:
                    return
                
                try:
                    # 检查是否在Offboard模式
                    flight_mode = await drone.telemetry.flight_mode()
                    if flight_mode.name != "OFFBOARD":
                        # 尝试启动Offboard模式
                        await drone.offboard.set_velocity_body(
                            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
                        await drone.offboard.start()
                    
                    # 发送速度命令
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(vx, vy, vz, yaw_rate))
                    
                except Exception:
                    pass
            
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
        """关闭系统，停止无人机移动"""
        # 停止无人机移动
        self.send_velocity_command(0, 0, 0, 0)
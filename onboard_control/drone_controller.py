"""无人机控制器模块 - 负责飞行控制和状态监控"""

import rclpy
from rclpy.node import Node
from ai_msgs.msg import PerceptionTargets
import time
import signal
import sys

from config import SYSTEM_CONFIG
from px4_connector import PX4Connector
from target_tracking import TargetTracker

class DroneController(Node):
    """无人机控制器类"""
    
    def __init__(self, config=None, px4_connector=None):
        super().__init__('drone_controller')
        
        # 配置
        self.config = config or SYSTEM_CONFIG
        
        # 使用传入的PX4连接器或创建新的
        self.px4_connector = px4_connector if px4_connector else PX4Connector(config=self.config)
        self.px4_connected = False
        
        # 设置飞行模式变化回调
        self.px4_connector.set_flight_mode_callback(self.on_flight_mode_changed)
        self.is_rtl_mode = False
        self.current_flight_mode = None
        
        # 目标跟踪器
        self.tracker = TargetTracker(
            image_width=self.config['image_width'],
            image_height=self.config['image_height'],
            max_roll_rate=self.config['tracking_max_roll_rate'],
            max_pitch_rate=self.config['tracking_max_pitch_rate'],
            max_yaw_rate=self.config['tracking_max_yaw_rate'],
            roll_rate_gain=self.config['roll_rate_gain'],
            pitch_rate_gain=self.config['pitch_rate_gain'],
            yaw_rate_gain=self.config['yaw_rate_gain'],
            thrust=self.config['default_thrust'],
            camera_fov_horizontal=self.config['camera_fov_horizontal'],
            camera_fov_vertical=self.config['camera_fov_vertical'],
            camera_tilt_angle=self.config['camera_tilt_angle']
        )
        
        # 目标检测相关变量
        self.last_detection_time = 0
        self.detection_msg_count = 0
        self.target_classes = self.config['target_classes']
        self.target_selection = self.config['target_selection']
        
        # 当前选中的目标
        self.current_target = None

        # 订阅目标检测话题
        self.detection_topic = self.config.get('detection_topic', '/hobot_dnn_detection')
        self.get_logger().info(f"订阅目标检测话题: {self.detection_topic}")
        
        # 创建订阅
        self.detection_sub = self.create_subscription(
            PerceptionTargets,
            self.detection_topic,
            self.detection_callback,
            10
        )
        
        # 创建控制循环定时器
        control_interval = 1.0 / self.config['control_loop_frequency']
        self.control_timer = self.create_timer(control_interval, self.control_loop)

        # 创建检测状态检查定时器
        self.detection_check_timer = self.create_timer(self.config['detection_check_interval'], self.check_detection_status)
        
        # 设置信号处理
        signal.signal(signal.SIGINT, self.signal_handler)
        signal.signal(signal.SIGTERM, self.signal_handler)
        
        self.get_logger().info("无人机控制器初始化完成")

    def on_flight_mode_changed(self, new_mode, old_mode):
        """飞行模式变化回调函数"""
        self.get_logger().info(f"飞行模式变化: {old_mode} -> {new_mode}")
        
        # 保存当前飞行模式
        self.current_flight_mode = str(new_mode)
        
        # 检查是否是返航模式
        self.is_rtl_mode = "RETURN_TO_LAUNCH" in self.current_flight_mode
        
        if self.is_rtl_mode:
            self.get_logger().warn("⚠️ RETURN_TO_LAUNCH模式，停止发送控制命令")
        else:
            self.get_logger().info("✅ 正常模式，可以发送控制命令")

    def detection_callback(self, msg):
        """目标检测回调函数"""
        self.last_detection_time = time.time()
        self.detection_msg_count += 1
        
        if not msg.targets:
            self.get_logger().debug("未检测到目标")
            return
            
        # 过滤目标类别
        valid_targets = []
        for target in msg.targets:
            if hasattr(target, 'rois') and target.rois:
                bbox = target.rois[0].rect
                confidence = getattr(target, 'score', 1.0)
                
                # 检查类别ID是否在目标列表中
                if target.type in self.target_classes:
                    valid_targets.append({
                        'x': bbox.x_offset + bbox.width // 2,
                        'y': bbox.y_offset + bbox.height // 2,
                        'width': bbox.width,
                        'height': bbox.height,
                        'confidence': confidence,
                        'class_id': target.type
                    })
        
        if valid_targets:
            self.get_logger().info(f"检测到 {len(valid_targets)} 个有效目标")
            
            # 选择目标
            if self.target_selection == 'largest':
                selected_target = max(valid_targets, key=lambda t: t['width'] * t['height'])
            elif self.target_selection == 'highest_confidence':
                selected_target = max(valid_targets, key=lambda t: t['confidence'])
            else:  # 'closest_to_center'
                center_x, center_y = self.config['image_width'] // 2, self.config['image_height'] // 2
                selected_target = min(valid_targets, 
                    key=lambda t: ((t['x'] - center_x)**2 + (t['y'] - center_y)**2)**0.5)
            
            self.get_logger().info(f"选中目标: x={selected_target['x']}, y={selected_target['y']}, 类型={selected_target['class_id']}")
            
            # 保存当前目标，由控制循环处理
            self.current_target = selected_target
        else:
            self.get_logger().debug("未检测到有效目标")
            self.current_target = None

    def control_loop(self):
        """控制循环"""
        if not self.px4_connected:
            # 尝试连接PX4
            if self.px4_connector.connect():
                self.px4_connected = True
                self.get_logger().info("✅ PX4连接成功")
            else:
                self.get_logger().debug("等待PX4连接...")
                return
        
        # 处理目标跟踪控制
        if self.current_target is not None:
            # 检查是否在RETURN_TO_LAUNCH模式
            if self.is_rtl_mode:
                self.get_logger().debug("RETURN_TO_LAUNCH模式激活，跳过控制命令发送")
                return
            
            # 计算控制命令
            roll_rate, pitch_rate, yaw_rate, thrust = self.tracker.calculate_control_command(
                self.current_target['x'], self.current_target['y']
            )
            
            # 发送控制命令（send_attitude_rate_command_sync内部会自动确保OFFBOARD模式）
            success = self.px4_connector.send_attitude_rate_command_sync(
                roll_rate, pitch_rate, yaw_rate, thrust
            )
            if success:
                self.get_logger().info(f"✅ 角速度命令已发送: roll={roll_rate:.1f}°/s, pitch={pitch_rate:.1f}°/s, yaw={yaw_rate:.1f}°/s, thrust={thrust:.2f}")
            else:
                self.get_logger().warn("❌ 控制命令发送失败")

    def check_detection_status(self):
        """检查检测状态"""
        current_time = time.time()
        if self.last_detection_time > 0:
            time_since_last = current_time - self.last_detection_time
            if time_since_last > self.config['target_lost_timeout']:
                self.get_logger().warn(f"⚠️ 目标丢失 {time_since_last:.1f}s")

    def send_stop_command(self):
        """发送停止指令"""
        if self.px4_connected:
            result = self.px4_connector.send_attitude_command_sync(0, 0, 0, self.config['emergency_thrust'])
            if result:
                self.get_logger().info("✅ 停止指令已发送")

    def signal_handler(self, signum, frame):
        """信号处理函数"""
        self.get_logger().info(f"收到信号 {signum}，正在关闭...")
        self.shutdown()
        sys.exit(0)

    def shutdown(self):
        """关闭控制器"""
        self.get_logger().info("正在关闭无人机控制器...")
        if self.px4_connector and self.px4_connected:
            try:
                # 发送停止命令
                self.send_stop_command()
                # 停止连接
                self.px4_connector.connected = False
                self.px4_connector.stop_mavsdk_server()
            except Exception as e:
                self.get_logger().error(f"关闭过程中出错: {e}")


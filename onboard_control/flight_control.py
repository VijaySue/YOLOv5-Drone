"""控制管理模块 - 负责飞行控制循环和状态管理"""

import logging
import time
from typing import Dict, Optional
from px4_connector import PX4Connector
from target_tracking import TargetTracker

class ControlManager:
    """控制管理器类"""
    
    def __init__(self, config: Dict, px4_connector: PX4Connector):
        """初始化控制管理器
        
        Args:
            config: 配置字典
            px4_connector: PX4连接器实例
        """
        self.config = config
        self.px4_connector = px4_connector
        self.logger = logging.getLogger(__name__)
        
        # 连接状态
        self.px4_connected = False
        
        # 飞行模式状态
        self.is_rtl_mode = False
        self.current_flight_mode = None
        
        # 目标跟踪器
        self.tracker = TargetTracker(
            image_width=config['image_width'],
            image_height=config['image_height'],
            max_roll_rate=config['tracking_max_roll_rate'],
            max_pitch_rate=config['tracking_max_pitch_rate'],
            max_yaw_rate=config['tracking_max_yaw_rate'],
            roll_rate_gain=config['roll_rate_gain'],
            pitch_rate_gain=config['pitch_rate_gain'],
            yaw_rate_gain=config['yaw_rate_gain'],
            thrust=config['default_thrust'],
            camera_fov_horizontal=config['camera_fov_horizontal'],
            camera_fov_vertical=config['camera_fov_vertical'],
            camera_tilt_angle=config['camera_tilt_angle']
        )
        
        # 当前目标
        self.current_target = None
        
        # 控制命令去重
        self.last_control_command = None
        self.last_control_time = 0
        self.min_control_interval = 0.05  # 最小控制间隔50ms
        
        # 设置飞行模式变化回调
        self.px4_connector.set_flight_mode_callback(self.on_flight_mode_changed)
    
    def on_flight_mode_changed(self, new_mode, old_mode):
        """飞行模式变化回调函数"""
        self.logger.info(f"飞行模式变化: {old_mode} -> {new_mode}")
        
        # 保存当前飞行模式
        self.current_flight_mode = str(new_mode)
        
        # 检查是否是返航模式
        self.is_rtl_mode = "RETURN_TO_LAUNCH" in self.current_flight_mode
        
        if self.is_rtl_mode:
            self.logger.warn("⚠️ RETURN_TO_LAUNCH模式，停止发送控制命令")
        else:
            self.logger.info("✅ 正常模式，可以发送控制命令")
    
    def update_target(self, target: Optional[Dict]):
        """更新当前目标
        
        Args:
            target: 目标字典，None表示无目标
        """
        self.current_target = target
    
    def execute_control_loop(self):
        """执行控制循环"""
        # 检查PX4连接
        if not self.px4_connected:
            if self.px4_connector.connect():
                self.px4_connected = True
                self.logger.info("✅ PX4连接成功")
            else:
                self.logger.debug("等待PX4连接...")
                return
        
        # 处理目标跟踪控制
        if self.current_target is not None:
            # 检查是否在RETURN_TO_LAUNCH模式
            if self.is_rtl_mode:
                self.logger.debug("RETURN_TO_LAUNCH模式激活，跳过控制命令发送")
                return
            
            # 频率限制检查
            current_time = time.time()
            if current_time - self.last_control_time < self.min_control_interval:
                return  # 跳过此次控制，避免频率过高
            
            # 计算控制命令
            roll_rate, pitch_rate, yaw_rate, thrust = self.tracker.calculate_control_command(
                self.current_target['x'], self.current_target['y']
            )
            
            # 控制命令去重检查
            current_command = (round(roll_rate, 1), round(pitch_rate, 1), round(yaw_rate, 1), round(thrust, 2))
            if self.last_control_command == current_command:
                return  # 跳过重复命令
            
            # 发送控制命令
            success = self.px4_connector.send_attitude_rate_command_sync(
                roll_rate, pitch_rate, yaw_rate, thrust
            )
            
            if success:
                self.last_control_command = current_command
                self.last_control_time = current_time
                self.logger.info(f"✅ 角速度命令已发送: roll={roll_rate:.1f}°/s, pitch={pitch_rate:.1f}°/s, yaw={yaw_rate:.1f}°/s, thrust={thrust:.2f}")
            else:
                self.logger.warn("❌ 控制命令发送失败")
    
    def send_stop_command(self):
        """发送停止指令"""
        if self.px4_connected:
            # 发送零角速度命令
            result = self.px4_connector.send_attitude_rate_command_sync(
                0, 0, 0, self.config['emergency_thrust']
            )
            if result:
                self.logger.info("✅ 停止指令已发送")
    
    def shutdown(self):
        """关闭控制管理器"""
        self.logger.info("正在关闭控制管理器...")
        if self.px4_connector and self.px4_connected:
            try:
                # 发送停止命令
                self.send_stop_command()
                # 停止连接
                self.px4_connector.connected = False
                self.px4_connector.stop_mavsdk_server()
            except Exception as e:
                self.logger.error(f"关闭过程中出错: {e}")
    

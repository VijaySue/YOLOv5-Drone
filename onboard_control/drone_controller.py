"""无人机控制器模块 - 负责目标检测和飞行控制"""

import rclpy
from rclpy.node import Node
from ai_msgs.msg import PerceptionTargets
import time
import threading

from target_tracking import TargetTracker

class DroneController(Node):
    """无人机控制器类"""
    
    def __init__(self, config, px4_connector):
        """初始化无人机控制器"""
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
        self.detection_enabled = True
        
        # 状态监控变量
        self.last_status_print_time = time.time()
        self.status_print_interval = 1.0  # 每秒输出一次状态
        
        # 订阅YOLO检测结果
        self.detection_sub = self.create_subscription(
            PerceptionTargets,
            '/hobot_dnn_detection',
            self.detection_callback,
            10
        )
        
        # 创建定时器
        self.control_timer = self.create_timer(0.02, self.control_loop)
        self.channel_check_timer = self.create_timer(0.1, self.check_control_channels)
        self.status_timer = self.create_timer(0.5, self.print_status)
        
        # 尝试连接PX4
        self.px4_connected = self.px4_connector.connect_px4()
        
        self.get_logger().info("无人机控制器初始化完成")
    
    def check_control_channels(self):
        """检查飞控通道状态，用于控制识别功能开关"""
        if not self.config.get('control_enabled', True) or not self.px4_connected:
            return
            
        def get_channel_task():
            import asyncio
            
            async def async_get_channel():
                drone = self.px4_connector.get_drone()
                if not drone:
                    return
                
                try:
                    manual_control = await drone.telemetry.manual_control()
                    
                    control_channel = self.config.get('control_channel', 'aux1')
                    control_threshold = self.config.get('control_threshold', 0.5)
                    
                    aux_value = getattr(manual_control, control_channel, 0.0)
                    new_state = aux_value > control_threshold
                    
                    if new_state != self.detection_enabled:
                        self.detection_enabled = new_state
                        if self.detection_enabled:
                            self.get_logger().info("识别功能已开启")
                        else:
                            self.get_logger().info("识别功能已关闭")
                            with self.target_lock:
                                self.detected_targets = []
                            self.send_velocity_command(0, 0, 0, 0)
                
                except Exception:
                    pass
            
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            loop.run_until_complete(async_get_channel())
            loop.close()
        
        channel_thread = threading.Thread(target=get_channel_task)
        channel_thread.daemon = True
        channel_thread.start()
    
    def detection_callback(self, msg):
        """处理检测结果回调"""
        if not self.detection_enabled:
            return
            
        with self.target_lock:
            self.detected_targets = []
            self.last_detection_time = time.time()
            
            if len(msg.targets) > 0:
                for target in msg.targets:
                    if target.type in self.config['target_classes']:
                        if hasattr(target, 'rois') and len(target.rois) > 0:
                            bbox = target.rois[0].rect
                            confidence = 1.0
                            if hasattr(target, 'score'):
                                confidence = target.score
                            
                            self.detected_targets.append([
                                bbox.x_offset, bbox.y_offset, 
                                bbox.width, bbox.height, 
                                confidence, target.type
                            ])
    
    def select_target(self, targets):
        """根据选择策略选择最佳目标"""
        if not targets:
            return None
            
        if self.config['target_selection'] in ['nearest', 'largest']:
            # 选择最大的目标（假设最大的目标最近）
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
        """主控制循环，根据检测结果控制无人机"""
        if not self.detection_enabled:
            return
            
        if not self.px4_connected:
            if not self.px4_connector.is_connected():
                self.px4_connected = self.px4_connector.connect_px4()
            return
        
        # 检查是否超时
        if time.time() - self.last_detection_time > self.config['target_lost_timeout']:
            with self.target_lock:
                if self.detected_targets:
                    self.detected_targets = []
                    self.send_velocity_command(0, 0, 0, 0)
            return
        
        # 处理检测到的目标
        with self.target_lock:
            if not self.detected_targets:
                self.send_velocity_command(0, 0, 0, 0)
                return
            
            best_target = self.select_target(self.detected_targets)
            if not best_target:
                return
                
            x, y, w, h, conf, target_type = best_target
            
            # 计算控制命令
            target_center_x = x + w / 2
            target_center_y = y + h / 2
            
            vx, vy, vz, yaw_rate = self.tracker.calculate_control_command(
                target_center_x, target_center_y, w, h
            )
            
            # 应用速度限制
            vx = self.config['forward_speed']
            vy = max(min(vy, self.config['max_lateral_speed']), -self.config['max_lateral_speed'])
            vz = max(min(vz, self.config['max_vertical_speed']), -self.config['max_vertical_speed'])
            yaw_rate = max(min(yaw_rate, self.config['max_yaw_rate']), -self.config['max_yaw_rate'])
            
            self.send_velocity_command(vx, vy, vz, yaw_rate)
    
    def send_velocity_command(self, vx, vy, vz, yaw_rate):
        """发送速度控制命令到PX4"""
        def send_command_task():
            import asyncio
            
            async def async_send_command():
                from mavsdk.offboard import VelocityBodyYawspeed
                
                drone = self.px4_connector.get_drone()
                if not drone:
                    return
                
                try:
                    flight_mode = await drone.telemetry.flight_mode()
                    if flight_mode.name != "OFFBOARD":
                        await drone.offboard.set_velocity_body(
                            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
                        await drone.offboard.start()
                    
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(vx, vy, vz, yaw_rate))
                    
                except Exception:
                    pass
            
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            loop.run_until_complete(async_send_command())
            loop.close()
        
        command_thread = threading.Thread(target=send_command_task)
        command_thread.daemon = True
        command_thread.start()
    
    def print_status(self):
        """定期输出无人机状态信息"""
        if not self.px4_connected:
            self.get_logger().info("PX4未连接")
            return
            
        def get_status_task():
            import asyncio
            
            async def async_get_status():
                drone = self.px4_connector.get_drone()
                if not drone:
                    return
                
                try:
                    # 获取各种状态信息（使用async for处理异步生成器）
                    battery_info = None
                    position_info = None
                    attitude_info = None
                    flight_mode_info = None
                    gps_info_data = None
                    health_info = None
                    
                    # 获取电池信息
                    battery_stream = None
                    try:
                        battery_stream = drone.telemetry.battery()
                        battery_info = await asyncio.wait_for(battery_stream.__anext__(), timeout=1.0)
                    except:
                        pass
                    finally:
                        if battery_stream:
                            try:
                                await battery_stream.aclose()
                            except:
                                pass
                    
                    # 获取位置信息
                    position_stream = None
                    try:
                        position_stream = drone.telemetry.position()
                        position_info = await asyncio.wait_for(position_stream.__anext__(), timeout=1.0)
                    except:
                        pass
                    finally:
                        if position_stream:
                            try:
                                await position_stream.aclose()
                            except:
                                pass
                    
                    # 获取姿态信息
                    attitude_stream = None
                    try:
                        attitude_stream = drone.telemetry.attitude_euler()
                        attitude_info = await asyncio.wait_for(attitude_stream.__anext__(), timeout=1.0)
                    except:
                        pass
                    finally:
                        if attitude_stream:
                            try:
                                await attitude_stream.aclose()
                            except:
                                pass
                    
                    # 获取飞行模式
                    flight_mode_stream = None
                    try:
                        flight_mode_stream = drone.telemetry.flight_mode()
                        flight_mode_info = await asyncio.wait_for(flight_mode_stream.__anext__(), timeout=1.0)
                    except:
                        pass
                    finally:
                        if flight_mode_stream:
                            try:
                                await flight_mode_stream.aclose()
                            except:
                                pass
                    
                    # 获取GPS信息
                    gps_stream = None
                    try:
                        gps_stream = drone.telemetry.gps_info()
                        gps_info_data = await asyncio.wait_for(gps_stream.__anext__(), timeout=1.0)
                    except:
                        pass
                    finally:
                        if gps_stream:
                            try:
                                await gps_stream.aclose()
                            except:
                                pass
                    
                    # 获取健康状态
                    health_stream = None
                    try:
                        health_stream = drone.telemetry.health()
                        health_info = await asyncio.wait_for(health_stream.__anext__(), timeout=1.0)
                    except:
                        pass
                    finally:
                        if health_stream:
                            try:
                                await health_stream.aclose()
                            except:
                                pass
                    
                    # 构建状态信息
                    status_msg = "\n----- 无人机状态 -----\n"
                    
                    if battery_info:
                        # 检查电池数据是否有效
                        if battery_info.voltage_v > 0:
                            status_msg += f"电池: {battery_info.remaining_percent*100:.1f}% ({battery_info.voltage_v:.2f}V)\n"
                        else:
                            status_msg += "电池: 飞控未启动或数据无效\n"
                    else:
                        status_msg += "电池: 数据不可用\n"
                    
                    if position_info:
                        # 检查位置数据是否有效
                        if abs(position_info.latitude_deg) > 0.001 or abs(position_info.longitude_deg) > 0.001:
                            status_msg += f"位置: 纬度={position_info.latitude_deg:.6f}, 经度={position_info.longitude_deg:.6f}, 高度={position_info.relative_altitude_m:.2f}m\n"
                        else:
                            status_msg += "位置: GPS未定位或飞控未启动\n"
                    else:
                        status_msg += "位置: 数据不可用\n"
                    
                    if attitude_info:
                        status_msg += f"姿态: 俯仰={attitude_info.pitch_deg:.1f}°, 横滚={attitude_info.roll_deg:.1f}°, 偏航={attitude_info.yaw_deg:.1f}°\n"
                    else:
                        status_msg += "姿态: 数据不可用\n"
                    
                    if flight_mode_info:
                        status_msg += f"飞行模式: {flight_mode_info.name}\n"
                    else:
                        status_msg += "飞行模式: 数据不可用\n"
                    
                    if gps_info_data:
                        status_msg += f"GPS: 卫星数={gps_info_data.num_satellites}, 修正类型={gps_info_data.fix_type}\n"
                    else:
                        status_msg += "GPS: 数据不可用\n"
                    
                    if health_info:
                        status_msg += (f"健康状态: 陀螺仪={health_info.is_gyrometer_calibration_ok}, "
                                     f"加速度计={health_info.is_accelerometer_calibration_ok}, "
                                     f"磁力计={health_info.is_magnetometer_calibration_ok}, "
                                     f"气压计={health_info.is_local_position_ok}\n")
                    else:
                        status_msg += "健康状态: 数据不可用\n"
                    
                    # 添加连接状态提示
                    status_msg += "连接状态: MAVSDK已连接，但飞控可能未完全启动\n"
                    status_msg += "建议: 检查飞控是否正常启动，或尝试重启飞控\n"
                    
                    # 添加目标检测信息
                    with self.target_lock:
                        if self.detected_targets:
                            best_target = self.select_target(self.detected_targets)
                            if best_target:
                                x, y, w, h, conf, target_type = best_target
                                status_msg += (
                                    f"目标检测: 类型={target_type}, 置信度={conf:.2f}, "
                                    f"位置=({x+w/2:.1f}, {y+h/2:.1f}), 大小={w*h:.1f}px²\n"
                                )
                        else:
                            status_msg += "目标检测: 未检测到目标\n"
                    
                    status_msg += "-----------------------"
                    self.get_logger().info(status_msg)
                    
                except Exception as e:
                    self.get_logger().error(f"获取状态信息时出错: {e}")
            
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            loop.run_until_complete(async_get_status())
            loop.close()
        
        status_thread = threading.Thread(target=get_status_task)
        status_thread.daemon = True
        status_thread.start()
    
    def shutdown(self):
        """关闭系统，停止无人机移动"""
        self.send_velocity_command(0, 0, 0, 0)

"""板载无人机控制模块 - 负责目标检测和飞行控制"""

import rclpy
from rclpy.node import Node
from ai_msgs.msg import PerceptionTargets
import time
import threading
import logging

from px4_connector import PX4Connector
from target_tracking import TargetTracker
from config import PX4_CONFIG, TRACKING_CONFIG, ATTACK_CONFIG, SYSTEM_CONFIG

# 配置日志
log_level = logging.DEBUG if SYSTEM_CONFIG['debug'] else logging.INFO
logging.basicConfig(level=log_level, format='%(asctime)s - %(name)s - %(levelname)s - %(message)s')

class OnboardDroneControl(Node):
    """板载无人机控制类"""
    
    def __init__(self):
        """初始化板载无人机控制器"""
        super().__init__('onboard_drone_control')
        
        self.get_logger().info("🚀 启动板载无人机检测与PX4控制系统")
        
        # 创建PX4连接器和目标跟踪器
        self.px4 = PX4Connector(config=PX4_CONFIG)
        self.px4_connected = False
        
        self.tracker = TargetTracker(
            image_width=TRACKING_CONFIG['image_width'],
            image_height=TRACKING_CONFIG['image_height'],
            fov_degrees=TRACKING_CONFIG['camera_fov_degrees']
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
            '/hobot_dnn_detection',
            self.detection_callback,
            10
        )
        
        # 创建控制循环定时器 (50Hz)
        self.control_timer = self.create_timer(0.02, self.control_loop)
        
        # 尝试连接PX4
        self.connect_px4()
        
        self.get_logger().info(f"系统初始化完成，等待检测结果...")
        self.get_logger().info(f"🎯 攻击目标类型: {self.target_classes[0]}")
        self.get_logger().info(f"飞行速度: {self.forward_speed} m/s")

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
        """处理检测结果回调"""
        with self.target_lock:
            self.detected_targets = []
            self.last_detection_time = time.time()
            
            if len(msg.targets) > 0:
                for target in msg.targets:
                    if target.type in self.target_classes:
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
                
                if self.detected_targets:
                    target_types = [t[5] for t in self.detected_targets]
                    self.get_logger().info(f"检测到 {len(self.detected_targets)} 个目标: {', '.join(target_types)}")
            elif SYSTEM_CONFIG['debug']:
                self.get_logger().info("未检测到目标")

    def select_target(self, targets):
        """根据选择策略选择最佳目标"""
        if not targets:
            return None
            
        if self.target_selection == 'nearest' or self.target_selection == 'largest':
            # 选择最大的目标（假设最大的目标最近）
            return max(targets, key=lambda x: x[2] * x[3])
        elif self.target_selection == 'center':
            # 选择最接近中心的目标
            center_x = TRACKING_CONFIG['image_width'] / 2
            center_y = TRACKING_CONFIG['image_height'] / 2
            return min(targets, key=lambda x: ((x[0] + x[2]/2) - center_x)**2 + ((x[1] + x[3]/2) - center_y)**2)
        else:
            # 默认选择置信度最高的目标
            return max(targets, key=lambda x: x[4])

    def control_loop(self):
        """主控制循环，根据检测结果控制无人机"""
        if not self.px4_connected:
            if not self.px4.is_connected():
                self.connect_px4()
            return
        
        # 检查是否超时
        if time.time() - self.last_detection_time > self.detection_timeout:
            with self.target_lock:
                if self.detected_targets:
                    self.detected_targets = []
                    self.get_logger().info("目标跟踪超时，停止控制")
                if self.px4_connected:
                    self.send_velocity_command(0, 0, 0, 0)
            return
        
        # 处理检测到的目标
        with self.target_lock:
            if not self.detected_targets:
                if self.px4_connected:
                    self.send_velocity_command(0, 0, 0, 0)
                return
            
            best_target = self.select_target(self.detected_targets)
            if not best_target:
                return
                
            x, y, w, h, conf, target_type = best_target
            
            # 计算目标中心点并获取控制命令
            target_center_x = x + w / 2
            target_center_y = y + h / 2
            
            vx, vy, vz, yaw_rate = self.tracker.calculate_control_command(
                target_center_x, target_center_y, w, h
            )
            
            # 应用速度限制
            vx = self.forward_speed
            vy = max(min(vy, self.max_lateral_speed), -self.max_lateral_speed)
            vz = max(min(vz, self.max_vertical_speed), -self.max_vertical_speed)
            yaw_rate = max(min(yaw_rate, self.max_yaw_rate), -self.max_yaw_rate)
            
            if self.px4_connected:
                self.send_velocity_command(vx, vy, vz, yaw_rate)
                self.get_logger().info(f"攻击目标: {target_type} | 控制命令: vx={vx:.2f}, vy={vy:.2f}, vz={vz:.2f}, yaw_rate={yaw_rate:.2f}")

    def send_velocity_command(self, vx, vy, vz, yaw_rate):
        """发送速度控制命令到PX4"""
        def send_command_task():
            import asyncio
            
            async def async_send_command():
                from mavsdk.offboard import VelocityBodyYawspeed
                
                drone = self.px4.get_drone()
                if not drone:
                    self.get_logger().error("无人机对象为空，无法发送命令")
                    return
                
                try:
                    # 添加连接检查
                    if not await drone.core.connection_state():
                        self.get_logger().error("PX4连接已断开，重新连接...")
                        self.px4_connected = False
                        return
                    
                    # 使用超时机制获取飞行模式
                    flight_mode = await asyncio.wait_for(
                        drone.telemetry.flight_mode().__anext__(), 
                        timeout=1.0
                    )
                    
                    if flight_mode.name != "OFFBOARD":
                        await drone.offboard.set_velocity_body(
                            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
                        await drone.offboard.start()
                        self.get_logger().info("已启动Offboard模式")
                    
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(vx, vy, vz, yaw_rate))
                    
                except asyncio.TimeoutError:
                    self.get_logger().error("获取飞行模式超时")
                except Exception as e:
                    self.get_logger().error(f"发送命令失败: {e}")
                    # 标记连接断开
                    self.px4_connected = False
            
            try:
                loop = asyncio.new_event_loop()
                asyncio.set_event_loop(loop)
                loop.run_until_complete(async_send_command())
            except Exception as e:
                self.get_logger().error(f"异步任务执行失败: {e}")
            finally:
                try:
                    loop.close()
                except:
                    pass
        
        command_thread = threading.Thread(target=send_command_task)
        command_thread.daemon = True
        command_thread.start()
    
    def shutdown(self):
        """关闭系统，停止无人机移动并清理资源"""
        self.get_logger().info("正在关闭系统...")
        if self.px4_connected:
            self.send_velocity_command(0, 0, 0, 0)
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
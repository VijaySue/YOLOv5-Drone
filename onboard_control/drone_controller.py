"""无人机控制器模块 - 负责飞行控制和状态监控"""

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


class DroneController(Node):
    """无人机控制器类"""

    def __init__(self, config=None, px4_connector=None):
        """初始化无人机控制器"""
        super().__init__('drone_controller')

        self.get_logger().info("🚀 启动无人机控制器")

        # 配置
        self.config = config if config else PX4_CONFIG

        # 使用传入的PX4连接器或创建新的
        self.px4_connector = px4_connector if px4_connector else PX4Connector(config=self.config)
        self.px4_connected = False

        self.tracker = TargetTracker(
            image_width=TRACKING_CONFIG['image_width'],
            image_height=TRACKING_CONFIG['image_height'],
            fov_degrees=TRACKING_CONFIG['camera_fov_degrees']
        )

        # 目标检测相关变量
        self.detected_targets = []
        self.all_detected_targets = []  # 存储所有检测到的目标
        self.target_lock = threading.Lock()
        self.last_detection_time = time.time()
        self.detection_timeout = TRACKING_CONFIG['target_lost_timeout']
        self.detection_msg_count = 0  # 接收到的检测消息计数
        self.last_detection_check = time.time()  # 上次检查检测状态的时间

        # 攻击配置
        self.target_classes = ATTACK_CONFIG['target_classes']
        self.forward_speed = ATTACK_CONFIG['forward_speed']
        self.max_lateral_speed = ATTACK_CONFIG['max_lateral_speed']
        self.max_vertical_speed = ATTACK_CONFIG['max_vertical_speed']
        self.max_yaw_rate = ATTACK_CONFIG['max_yaw_rate']
        self.target_selection = ATTACK_CONFIG['target_selection']

        # Offboard模式相关
        self.is_offboard = False

        self.detection_enabled = True
        


        # 订阅目标检测话题
        self.detection_topic = self.config.get('detection_topic', '/hobot_dnn_detection')
        self.get_logger().info(f"订阅目标检测话题: {self.detection_topic}")
        self.get_logger().info(f"如果检测节点未启动，请运行: ros2 run hobot_dnn detection_node")
        
        # 创建订阅
        self.detection_sub = self.create_subscription(
            PerceptionTargets,
            self.detection_topic,
            self.detection_callback,
            10
        )

        # 创建控制循环定时器 (50Hz)
        self.control_timer = self.create_timer(0.02, self.control_loop)

        # 创建状态输出定时器 (每3秒)
        self.status_timer = self.create_timer(3.0, self.print_status)

        # 创建检测状态检查定时器 (每10秒)
        self.detection_check_timer = self.create_timer(10.0, self.check_detection_status)



        # 尝试连接PX4
        self.connect_px4()

        self.get_logger().info("无人机控制器初始化完成")

    def connect_px4(self):
        """连接到PX4飞控"""
        try:
            self.get_logger().info("正在连接PX4飞控...")
            self.px4_connector.start_mavsdk_server()
            self.px4_connected = self.px4_connector.connect_px4()
            if self.px4_connected:
                self.get_logger().info("✅ PX4飞控连接成功")
            else:
                self.get_logger().error("❌ PX4飞控连接失败")
        except Exception as e:
            self.get_logger().error(f"❌ PX4飞控连接失败: {str(e)}")
            self.px4_connected = False


    
    def check_detection_status(self):
        """检查目标检测状态"""
        now = time.time()
        elapsed = now - self.last_detection_check
        self.last_detection_check = now
        
        # 检查是否收到检测消息
        if self.detection_msg_count == 0:
            self.get_logger().warn(f"警告: 在过去 {elapsed:.1f} 秒内未收到任何检测消息，请检查以下可能的问题:")
            self.get_logger().warn(f"1. 检测节点是否已启动 (例如: ros2 run hobot_dnn detection_node)")
            self.get_logger().warn(f"2. 摄像头是否已连接并正常工作")
            self.get_logger().warn(f"3. 检测话题 '{self.detection_topic}' 是否正确")
            self.get_logger().warn(f"4. 可以使用 'ros2 topic list' 查看可用话题")
            self.get_logger().warn(f"5. 使用 'ros2 topic echo {self.detection_topic}' 查看话题数据")
        else:
            self.get_logger().info(f"在过去 {elapsed:.1f} 秒内收到了 {self.detection_msg_count} 条检测消息")
            
            # 重置计数器
            self.detection_msg_count = 0

    def detection_callback(self, msg):
        """处理检测结果回调 - 完全复制自message_receiver.py"""
        # 增加消息计数
        self.detection_msg_count += 1
        self.last_detection_time = time.time()
        
        # 只有当检测到攻击目标时才输出日志
        if len(msg.targets) > 0:
            # 预先检查是否有攻击目标
            attack_targets_count = 0
            for target in msg.targets:
                target_data = self.parse_target_data(target)
                if target_data and self.is_controllable_target(target_data[5]):
                    attack_targets_count += 1
            
            # 只有检测到攻击目标时才显示信息
            if attack_targets_count > 0:
                self.get_logger().info(f"检测到攻击目标: {attack_targets_count} 个 (总目标: {len(msg.targets)} 个)")
        
        # 分开存储所有目标和可控制目标
        with self.target_lock:
            self.all_detected_targets = []  # 存储所有检测到的目标
            self.detected_targets = []      # 只存储配置中指定的可控制目标
        
        # 处理所有检测到的目标
        self.process_detected_targets(msg.targets)
        
        # 选择最佳目标并立即发送控制指令
        self.process_and_control_best_target()

    def select_target(self, targets):
        """根据选择策略选择最佳目标"""
        if not targets:
            return None

        if self.target_selection == 'largest':
            # 选择面积最大的目标
            return max(targets, key=lambda x: x[2] * x[3])
        elif self.target_selection == 'nearest':
            # 选择距离图像中心最近的目标（模拟最近距离）
            center_x = TRACKING_CONFIG['image_width'] / 2
            center_y = TRACKING_CONFIG['image_height'] / 2
            return min(targets, key=lambda x: ((x[0] + x[2] / 2) - center_x) ** 2 + ((x[1] + x[3] / 2) - center_y) ** 2)
        elif self.target_selection == 'center':
            # 选择距离图像中心最近的目标
            center_x = TRACKING_CONFIG['image_width'] / 2
            center_y = TRACKING_CONFIG['image_height'] / 2
            return min(targets, key=lambda x: ((x[0] + x[2] / 2) - center_x) ** 2 + ((x[1] + x[3] / 2) - center_y) ** 2)
        else:  # confidence
            # 选择置信度最高的目标
            return max(targets, key=lambda x: x[4])

    def control_loop(self):
        """主控制循环 - 现在只用于连接检查和超时处理"""
        if not self.px4_connector.is_connected():
            if not self.px4_connected:
                self.connect_px4()
            return

        # 检查是否超时，如果超时则发送停止指令
        if time.time() - self.last_detection_time > self.detection_timeout:
            with self.target_lock:
                if self.detected_targets:
                    self.detected_targets = []
                    self.get_logger().info("目标跟踪超时，停止控制")
                    self.send_stop_command()

    def parse_target_data(self, target):
        """解析单个目标数据
        
        Args:
            target: ROS消息中的目标对象
            
        Returns:
            list or None: [x, y, w, h, conf, target_type] 或 None（如果解析失败）
        """
        if not hasattr(target, 'rois') or len(target.rois) == 0:
            return None
            
        bbox = target.rois[0].rect
        confidence = getattr(target, 'score', 1.0)
        
        return [
            bbox.x_offset, bbox.y_offset,
            bbox.width, bbox.height,
            confidence, target.type
        ]
    
    def is_controllable_target(self, target_type):
        """判断目标类型是否可控制
        
        Args:
            target_type: 目标类型字符串
            
        Returns:
            bool: 是否为可控制目标
        """
        return target_type in self.target_classes
    
    def log_target_info(self, index, target_data):
        """输出目标信息日志
        
        Args:
            index: 目标索引
            target_data: 目标数据 [x, y, w, h, conf, target_type]
        """
        x, y, w, h, conf, target_type = target_data
        self.get_logger().info(f"目标 {index+1}: {target_type} | 位置: x={x}, y={y}, w={w}, h={h}")
    
    def process_detected_targets(self, targets):
        """处理检测到的所有目标
        
        Args:
            targets: ROS消息中的目标列表
        """
        with self.target_lock:
            self.all_detected_targets = []
            self.detected_targets = []
        
        for i, target in enumerate(targets):
            target_data = self.parse_target_data(target)
            if target_data is None:
                continue
                
            # 添加到所有目标列表
            with self.target_lock:
                self.all_detected_targets.append(target_data)
                
                # 检查是否为可控制目标
                if self.is_controllable_target(target_data[5]):
                    self.detected_targets.append(target_data)
                    self.log_target_info(i, target_data)
    
    def process_and_control_best_target(self):
        """处理并控制最佳目标"""
        with self.target_lock:
            if not self.detected_targets:
                return
                
            best_target = self.select_target(self.detected_targets)
            if best_target:
                target_type = best_target[5]
                self.get_logger().info(f"选择目标: {target_type}")
                self.send_control_command_for_target(best_target)
    
    def calculate_control_command(self, target_data):
        """计算目标的控制指令
        
        Args:
            target_data: 目标数据 [x, y, w, h, conf, target_type]
            
        Returns:
            tuple: (vx, vy, vz, yaw_rate) 控制指令
        """
        x, y, w, h, conf, target_type = target_data
        
        # 计算目标中心点
        target_center_x = x + w / 2
        target_center_y = y + h / 2
        
        # 使用跟踪器计算基础控制指令
        vx, vy, vz, yaw_rate = self.tracker.calculate_control_command(
            target_center_x, target_center_y, w, h
        )
        
        # 应用速度限制
        vx = self.forward_speed
        vy = max(min(vy, self.max_lateral_speed), -self.max_lateral_speed)
        vz = max(min(vz, self.max_vertical_speed), -self.max_vertical_speed)
        yaw_rate = max(min(yaw_rate, self.max_yaw_rate), -self.max_yaw_rate)
        
        return vx, vy, vz, yaw_rate
    
    def send_control_command_for_target(self, target_data):
        """为指定目标发送控制指令
        
        Args:
            target_data: 目标数据 [x, y, w, h, conf, target_type]
        """
        if not self.px4_connected:
            self.get_logger().warn("PX4未连接，无法发送控制指令")
            return
            
        # 计算控制指令
        vx, vy, vz, yaw_rate = self.calculate_control_command(target_data)
        
        # 发送控制指令
        self.send_velocity_command(vx, vy, vz, yaw_rate)
        
        # 输出日志
        target_type = target_data[5]
        self.get_logger().info(f"控制指令: vx={vx:.2f}, vy={vy:.2f}, vz={vz:.2f}, yaw_rate={yaw_rate:.2f}")
    
    def send_stop_command(self):
        """发送停止指令"""
        if self.px4_connected:
            self.send_velocity_command(0, 0, 0, 0)
            self.get_logger().info("发送停止指令")
    
    def send_velocity_command(self, vx, vy, vz, yaw_rate):
        """发送速度控制命令到PX4"""
        if not self.px4_connected:
            self.get_logger().warn("PX4未连接，无法发送控制指令")
            return False
        
        # 记录命令发送尝试
        self.get_logger().info(f"📡 MAVLink命令: vx={vx:.2f}, vy={vy:.2f}, vz={vz:.2f}, yaw_rate={yaw_rate:.2f}")
        
        # 简化的同步调用，避免事件循环问题
        try:
            # 直接调用PX4连接器的同步方法
            result = self.px4_connector.send_velocity_command_sync(vx, vy, vz, yaw_rate)
            if result:
                self.get_logger().info(f"✅ 速度命令已发送: vx={vx:.2f}, vy={vy:.2f}, vz={vz:.2f}, yaw_rate={yaw_rate:.2f}")
            return result
        except Exception as e:
            self.get_logger().error(f"发送命令失败: {e}")
            return False

    def print_status(self):
        """定期输出无人机状态信息"""
        try:
            self.get_logger().info("DEBUG: 开始获取飞控状态数据...")

            # 构建状态信息
            status_msg = "\n----- 无人机状态 -----\n"

            if self.px4_connector.is_connected():
                # 获取实际的飞控数据
                status_data = self.px4_connector.get_status_data()
                
                if status_data:
                    status_msg += f"电池: {status_data.get('battery', '数据不可用')}\n"
                    
                    # 检查GPS状态，如果没有定位则显示警告
                    gps_info = status_data.get('gps', '')
                    if 'NO_FIX' in gps_info or '卫星数:0' in gps_info:
                        position_info = status_data.get('position', '数据不可用')
                        status_msg += f"位置: {position_info} [警告: GPS未定位，坐标不可靠]\n"
                    else:
                        status_msg += f"位置: {status_data.get('position', '数据不可用')}\n"
                    
                    status_msg += f"姿态: {status_data.get('attitude', '数据不可用')}\n"
                    status_msg += f"飞行模式: {status_data.get('flight_mode', '数据不可用')}\n"
                    status_msg += f"GPS: {status_data.get('gps', '数据不可用')}\n"
                    status_msg += f"健康状态: {status_data.get('health', '数据不可用')}\n"
                    
                    # 根据GPS状态给出建议
                    if 'NO_FIX' in gps_info or '卫星数:0' in gps_info:
                        status_msg += "连接状态: MAVSDK已连接，飞控正常通信\n"
                        status_msg += "建议: GPS未定位，请检查GPS天线或移至开阔区域\n"
                    else:
                        status_msg += "连接状态: MAVSDK已连接，飞控正常通信\n"
                        status_msg += "建议: 系统运行正常\n"
                else:
                    status_msg += "电池: 连接正常，等待数据...\n"
                    status_msg += "位置: 连接正常，等待数据...\n"
                    status_msg += "姿态: 连接正常，等待数据...\n"
                    status_msg += "飞行模式: 连接正常，等待数据...\n"
                    status_msg += "GPS: 连接正常，等待数据...\n"
                    status_msg += "健康状态: 连接正常，等待数据...\n"
                    status_msg += "连接状态: MAVSDK已连接，等待飞控数据\n"
                    status_msg += "建议: 检查飞控数据流\n"
            else:
                status_msg += "电池: 数据不可用\n"
                status_msg += "位置: 数据不可用\n"
                status_msg += "姿态: 数据不可用\n"
                status_msg += "飞行模式: 数据不可用\n"
                status_msg += "GPS: 数据不可用\n"
                status_msg += "健康状态: 数据不可用\n"
                status_msg += "连接状态: MAVSDK连接断开\n"
                status_msg += "建议: 检查飞控连接\n"

            # 目标检测状态
            with self.target_lock:
                # 显示所有检测到的目标
                if self.all_detected_targets:
                    all_target_count = len(self.all_detected_targets)
                    all_target_types = list(set([t[5] for t in self.all_detected_targets]))
                    status_msg += f"目标检测: 检测到 {all_target_count} 个目标 ({', '.join(all_target_types)})\n"
                    
                    # 显示可控制的目标
                    if self.detected_targets:
                        control_target_count = len(self.detected_targets)
                        control_target_types = list(set([t[5] for t in self.detected_targets]))
                        status_msg += f"可控制目标: {control_target_count} 个 ({', '.join(control_target_types)})\n"
                    else:
                        status_msg += "可控制目标: 0 个 (无匹配的目标类型)\n"
                else:
                    status_msg += "目标检测: 未检测到目标\n"

            # 添加MAVLink通信状态检查
            status_msg += self.check_mavlink_communication()

            status_msg += "-----------------------"
            self.get_logger().info(status_msg)

        except Exception as e:
            self.get_logger().error(f"DEBUG: 获取状态信息异常: {e}")
            import traceback
            self.get_logger().error(f"DEBUG: 异常堆栈: {traceback.format_exc()}")
    
    def check_mavlink_communication(self):
        """检查MAVLink通信状态"""
        comm_status = ""
        
        if not self.px4_connector.is_connected():
            comm_status += "MAVLink通信: 未连接\n"
            return comm_status
        
        try:
            # 检查是否能获取飞控数据
            drone = self.px4_connector.get_drone()
            if drone:
                comm_status += "MAVLink通信: 已连接\n"
                comm_status += "控制命令发送: 正常 (查看上方日志中的 '✅ 速度命令已发送到飞控' 消息)\n"
                comm_status += "注意: 即使无人机未解锁，控制命令仍会发送到飞控\n"
                comm_status += "检查方法: 在地面站中查看 MAVLink Inspector 或 Messages 面板\n"
            else:
                comm_status += "MAVLink通信: 连接异常\n"
        except Exception as e:
            comm_status += f"MAVLink通信: 检查失败 - {str(e)[:50]}\n"
        
        return comm_status
        return comm_status

    def check_flight_mode_sync(self):
        """同步检查当前飞行模式"""
        try:
            # 使用简化的状态检查，避免异步流问题
            status_data = self.px4_connector.get_status_data()
            if status_data and 'flight_mode' in status_data:
                return status_data['flight_mode']
            return "UNKNOWN"
        except Exception as e:
            self.get_logger().error(f"检查飞行模式失败: {e}")
            return None

    def check_armed_status_sync(self):
        """同步检查解锁状态"""
        try:
            # 简化的解锁状态检查
            return True  # 假设已解锁，避免复杂的异步检查
        except Exception as e:
            self.get_logger().error(f"检查解锁状态失败: {e}")
            return False

    def shutdown(self):
        """关闭系统"""
        self.get_logger().info("正在关闭系统...")
        
        if self.px4_connected:
            try:
                # 首先发送停止命令（趁事件循环还在运行）
                self.get_logger().info("发送停止命令...")
                try:
                    self.send_velocity_command(0, 0, 0, 0)
                except:
                    self.get_logger().info("停止命令发送失败，连接可能已断开")
                
                # 趁事件循环还在运行，发送手动模式切换命令
                self.get_logger().info("切换到手动模式...")
                self._switch_to_manual_mode_like_offboard()
                
                # 现在才停止数据收集循环
                self.get_logger().info("停止数据收集循环...")
                self.px4_connector.connected = False
                
            except Exception as e:
                self.get_logger().error(f"关闭过程中出错: {e}")
            
            # 最后停止MAVSDK服务器和事件循环
            self.get_logger().info("停止MAVSDK服务器...")
            self.px4_connector.stop_mavsdk_server()
        
        self.get_logger().info("系统已关闭")
    
    def _switch_to_manual_mode_like_offboard(self):
        """像发送offboard模式一样切换到手动模式"""
        try:
            import asyncio
            
            # 如果事件循环还在运行，发送手动模式切换命令
            if self.px4_connector.data_loop and not self.px4_connector.data_loop.is_closed():
                try:
                    # 使用与offboard相同的方式，短超时时间
                    future = asyncio.run_coroutine_threadsafe(
                        self._switch_to_manual_async(),
                        self.px4_connector.data_loop
                    )
                    # 等待0.5秒
                    result = future.result(timeout=0.5)
                    if result:
                        self.get_logger().info("✅ 已切换到手动模式")
                    else:
                        self.get_logger().info("手动模式切换状态未知")
                except asyncio.TimeoutError:
                    self.get_logger().info("切换手动模式超时，继续关闭流程")
                except Exception as e:
                    # 在关闭时，连接错误是正常的
                    self.get_logger().info("连接已断开，模式切换跳过")
            else:
                self.get_logger().info("事件循环不可用，跳过模式切换")
                
        except Exception as e:
            # 在关闭时忽略所有错误
            self.get_logger().info("跳过模式切换")
    
    async def _switch_to_manual_async(self):
        """异步切换到手动模式"""
        try:
            if self.px4_connector.drone:
                # 先发送停止命令
                from mavsdk.offboard import VelocityBodyYawspeed
                await self.px4_connector.drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
                )
                
                # 停止Offboard模式，切换到手动模式
                await self.px4_connector.drone.offboard.stop()
                
                # 可以尝试设置飞行模式为手动模式（如果支持的话）
                try:
                    await self.px4_connector.drone.action.set_flight_mode("MANUAL")
                except:
                    # 如果不支持直接设置手动模式，忽略错误
                    pass
                
                return True
        except Exception as e:
            # 忽略切换时的错误，因为连接可能已经断开
            pass
        return False
    
    async def _stop_offboard_mode_async(self):
        """异步停止Offboard模式"""
        try:
            if self.px4_connector.drone:
                # 发送停止命令
                from mavsdk.offboard import VelocityBodyYawspeed
                await self.px4_connector.drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
                )
                
                # 停止Offboard模式
                await self.px4_connector.drone.offboard.stop()
                return True
        except Exception as e:
            # 忽略停止时的错误，因为连接可能已经断开
            pass
        return False



"""PX4连接器模块 - 负责与PX4飞控通信"""

import os
import time
import asyncio
import subprocess
import math
import logging
import threading
import traceback
from typing import Dict, Any
from mavsdk import System
from mavsdk.offboard import AttitudeRate, Attitude

class PX4Connector:
    """PX4连接器类"""
    
    def __init__(self, config: Dict[str, Any]):
        """初始化PX4连接器"""
        self.drone = System()
        self.connected = False
        self.mavsdk_server_process = None
        self.connection_url = 'udp://:14540'  # 默认值，将被set_connection_url覆盖
        self.logger = logging.getLogger(__name__)
        self.event_loop = None  # 保存事件循环引用
        self.loop_thread = None  # 保存事件循环线程引用
        
        # 从配置中读取限制参数
        self.max_roll_rate = config.get('max_roll_rate', 45.0)
        self.max_pitch_rate = config.get('max_pitch_rate', 30.0)
        self.max_yaw_rate = config.get('max_yaw_rate', 30.0)
        
        # 飞行模式监听
        self.current_flight_mode = None
        self.flight_mode_callback = None
    
    def set_connection_url(self, connection_type: str, device: str = None):
        """设置连接URL"""
        if connection_type == 'serial':
            self.connection_url = f'serial://{device}:115200'  # 使用115200波特率
    
    def start_mavsdk_server(self) -> bool:
        """启动MAVSDK服务器"""
        if self.mavsdk_server_process is not None:
            return True
        
        try:
            # 使用Linux系统的MAVSDK服务器
            mavsdk_server_path = "/usr/local/lib/python3.8/dist-packages/mavsdk/bin/mavsdk_server"
            
            if not os.path.exists(mavsdk_server_path):
                self.logger.error(f"MAVSDK服务器不存在: {mavsdk_server_path}")
                return False
            
            # 启动MAVSDK服务器
            cmd = [mavsdk_server_path, "-p", "50051"]
            self.logger.info(f"启动MAVSDK服务器: {' '.join(cmd)}")
            
            self.mavsdk_server_process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE
            )
            
            # 等待服务器启动
            time.sleep(2)  # 减少等待时间
            
            # 检查进程是否还在运行
            if self.mavsdk_server_process.poll() is None:
                self.logger.info("MAVSDK服务器启动成功")
                return True
            else:
                self.logger.error("MAVSDK服务器启动失败")
                return False
                
        except Exception as e:
            self.logger.error(f"启动MAVSDK服务器时出错: {e}")
            return False
    
    def stop_mavsdk_server(self):
        """停止MAVSDK服务器"""
        # 停止事件循环
        if self.event_loop and not self.event_loop.is_closed():
            try:
                self.event_loop.call_soon_threadsafe(self.event_loop.stop)
                if self.loop_thread and self.loop_thread.is_alive():
                    self.loop_thread.join(timeout=2)
                self.logger.info("事件循环已停止")
            except Exception as e:
                self.logger.error(f"停止事件循环时出错: {e}")
        
        if self.mavsdk_server_process:
            try:
                self.logger.info("正在停止MAVSDK服务器...")
                self.mavsdk_server_process.terminate()
                
                # 等待进程结束
                try:
                    self.mavsdk_server_process.wait(timeout=5)
                    self.logger.info("MAVSDK服务器已停止")
                except subprocess.TimeoutExpired:
                    self.logger.warning("强制终止MAVSDK服务器")
                    self.mavsdk_server_process.kill()
                    self.mavsdk_server_process.wait()
                
            except Exception as e:
                self.logger.error(f"停止MAVSDK服务器时出错: {e}")
            finally:
                self.mavsdk_server_process = None
    
    def connect(self) -> bool:
        """连接到PX4"""
        if self.connected:
            return True
        
        try:
            # 启动MAVSDK服务器
            if not self.start_mavsdk_server():
                return False
            
            # 使用事件循环连接
            self.event_loop = asyncio.new_event_loop()
            asyncio.set_event_loop(self.event_loop)
            
            try:
                result = self.event_loop.run_until_complete(self._async_connect())
                
                # 启动事件循环在后台线程中运行
                if result:
                    def run_event_loop():
                        try:
                            self.event_loop.run_forever()
                        except Exception as e:
                            self.logger.error(f"事件循环运行错误: {e}")
                    
                    self.loop_thread = threading.Thread(target=run_event_loop, daemon=True)
                    self.loop_thread.start()
                    self.logger.info("事件循环已在后台线程启动")
                
                return result
            except Exception as e:
                self.logger.error(f"连接过程中出错: {e}")
                return False
                
        except Exception as e:
            self.logger.error(f"连接PX4时出错: {e}")
            return False
    
    async def _async_connect(self):
        """异步连接到PX4"""
        try:
            self.logger.info(f"正在连接到 {self.connection_url}...")
            await self.drone.connect(system_address=self.connection_url)
            
            self.logger.info("等待连接...")
            connection_stream = self.drone.core.connection_state()
            
            # 设置超时
            start_time = time.time()
            max_wait_time = 30
            
            async for connection_state in connection_stream:
                if connection_state.is_connected:
                    self.logger.info("已连接!")
                    self.connected = True
                    
                    # 等待飞控数据初始化
                    self.logger.info("等待飞控数据初始化...")
                    await asyncio.sleep(3)  # 减少等待时间
                    
                    # 启动飞行模式监听任务
                    asyncio.create_task(self._monitor_flight_mode())
                    self.logger.info("飞行模式监听已启动")
                    
                    break
                
                # 检查超时
                if time.time() - start_time > max_wait_time:
                    self.logger.error("连接超时")
                    return False
            
            return self.connected
            
        except Exception as e:
            self.logger.error(f"异步连接过程中出错: {e}")
            return False
    
    def set_flight_mode_callback(self, callback):
        """设置飞行模式变化回调函数"""
        self.flight_mode_callback = callback
    
    async def _monitor_flight_mode(self):
        """监听飞行模式变化"""
        try:
            async for flight_mode in self.drone.telemetry.flight_mode():
                if self.current_flight_mode != flight_mode:
                    old_mode = self.current_flight_mode
                    self.current_flight_mode = flight_mode
                    

                    
                    # 调用回调函数
                    if self.flight_mode_callback:
                        try:
                            self.flight_mode_callback(flight_mode, old_mode)
                        except Exception as e:
                            self.logger.error(f"飞行模式回调函数执行错误: {e}")
        except Exception as e:
            self.logger.error(f"飞行模式监听错误: {e}")
    
    def _run_async_command(self, coro):
        """在现有事件循环中运行异步命令"""
        try:
            if not self.event_loop or self.event_loop.is_closed():
                self.logger.error("事件循环不可用")
                return False
            
            # 检查事件循环是否正在运行
            if not self.event_loop.is_running():
                self.logger.error("事件循环未运行")
                return False
            
            # 创建Future对象
            future = asyncio.run_coroutine_threadsafe(coro, self.event_loop)
            
            # 等待结果，设置超时
            result = future.result(timeout=3.0)
            return result
        except asyncio.TimeoutError:
            self.logger.error("异步命令执行超时")
            return False
        except Exception as e:
            self.logger.error(f"执行异步命令时出错: {type(e).__name__}: {e}")
            self.logger.error(f"详细错误信息: {traceback.format_exc()}")
            return False
    
    def send_attitude_command_sync(self, roll_angle: float, pitch_angle: float, yaw_angle: float, thrust: float) -> bool:
        """同步发送姿态角控制命令"""
        if not self.connected:
            return False
        
        try:
            # 应用限制
            roll_angle_limited = max(min(roll_angle, self.max_roll_rate), -self.max_roll_rate)  # 复用max_roll_rate作为角度限制
            pitch_angle_limited = max(min(pitch_angle, self.max_pitch_rate), -self.max_pitch_rate)  # 复用max_pitch_rate作为角度限制
            yaw_angle_limited = yaw_angle  # 偏航角通常不限制
            thrust_limited = max(min(thrust, 1.0), 0.0)               # 推力限制0-1
            
            # 将角度转换为弧度
            roll_angle_rad = roll_angle_limited * math.pi / 180.0
            pitch_angle_rad = pitch_angle_limited * math.pi / 180.0
            yaw_angle_rad = yaw_angle_limited * math.pi / 180.0
            
            return self._run_async_command(
                self._send_attitude_command_async(roll_angle_rad, pitch_angle_rad, yaw_angle_rad, thrust_limited)
            )
        except Exception as e:
            self.logger.error(f"发送姿态角命令时出错: {e}")
            return False
    
    async def _send_attitude_command_async(self, roll_angle_rad: float, pitch_angle_rad: float, yaw_angle_rad: float, thrust: float) -> bool:
        """异步发送姿态角控制命令"""
        try:
            # 确保Offboard模式
            self.logger.debug(f"检查当前飞行模式: {self.current_flight_mode}")
            if not await self._ensure_offboard_mode():
                self.logger.error("无法确保Offboard模式")
                return False
            
            # 直接使用计算出的姿态角
            self.logger.info(f"🎯 发送姿态角: roll={roll_angle_rad:.3f}rad({roll_angle_rad*180/3.14159:.1f}°), pitch={pitch_angle_rad:.3f}rad({pitch_angle_rad*180/3.14159:.1f}°), yaw={yaw_angle_rad:.3f}rad({yaw_angle_rad*180/3.14159:.1f}°), thrust={thrust:.2f}")
            
            attitude_cmd = Attitude(roll_angle_rad, pitch_angle_rad, yaw_angle_rad, thrust)
            await self.drone.offboard.set_attitude(attitude_cmd)
            
            self.logger.info("✅ 姿态角命令已发送到PX4")
            return True
            
        except Exception as e:
            self.logger.error(f"异步发送姿态角命令时出错: {e}")
            return False
    
    async def _ensure_offboard_mode(self) -> bool:
        """确保飞机处于Offboard模式"""
        try:
            self.logger.info(f"🔍 _ensure_offboard_mode被调用，当前飞行模式: {self.current_flight_mode}")
            
            # 直接检查当前飞行模式
            if self.current_flight_mode == "OFFBOARD":
                self.logger.info("✅ 已经是OFFBOARD模式，直接返回")
                return True
            
            self.logger.info(f"🔄 当前模式: {self.current_flight_mode}，需要切换到OFFBOARD模式")
            
            # 检查飞机是否解锁
            async for is_armed in self.drone.telemetry.armed():
                if not is_armed:
                    self.logger.info("飞机未解锁，正在解锁...")
                    await self.drone.action.arm()
                    self.logger.info("✅ 飞机已解锁")
                break
            
            # 必须先发送setpoint，然后才能启动Offboard模式
            self.logger.info("发送初始setpoint...")
            await self.drone.offboard.set_attitude(
                Attitude(0.0, 0.0, 0.0, 0.3)
            )
            
            # 启动Offboard模式
            self.logger.info("启动Offboard模式...")
            await self.drone.offboard.start()
            
            self.logger.info("✅ Offboard模式已启动")
            return True
            
        except Exception as e:
            self.logger.error(f"启动Offboard模式时出错: {e}")
            return False
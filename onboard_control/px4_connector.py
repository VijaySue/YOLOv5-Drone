"""PX4连接器模块 - 负责与PX4飞控通信"""

import os
import time
import subprocess
import threading
import signal
import asyncio
from typing import Dict, Any

class PX4Connector:
    """PX4连接器类，负责与PX4飞控通信"""
    
    def __init__(self, config: Dict[str, Any]):
        """初始化PX4连接器"""
        self.config = config
        self.mavsdk_server_address = config.get('mavsdk_server_address', 'localhost')
        self.mavsdk_server_port = config.get('mavsdk_server_port', 50051)
        self.connection_url = config.get('connection_url_serial_linux', 'serial:///dev/ttyACM0:115200')
        self.mavsdk_server_process = None
        self.drone = None
        self.connected = False
        self.data_loop = None
        self.offboard_started = False  # 标记Offboard模式是否已启动
    
    def set_connection_url(self, connection_type: str, device: str = None):
        """设置连接URL"""
        if connection_type == 'serial':
            self.connection_url = f'serial://{device}:115200'  # 使用115200波特率
    
    def start_mavsdk_server(self) -> bool:
        """启动MAVSDK服务器"""
        if self.mavsdk_server_process is not None:
            return True
        
        try:
            current_dir = os.path.dirname(os.path.abspath(__file__))
            
            # 使用Linux系统的MAVSDK服务器
            mavsdk_server_path = "/usr/local/lib/python3.8/dist-packages/mavsdk/bin/mavsdk_server"
            if not os.path.exists(mavsdk_server_path):
                # 尝试查找其他可能的路径
                mavsdk_server_path = os.path.join(current_dir, "mavsdk_server_linux_x64")
                if not os.path.exists(mavsdk_server_path):
                    mavsdk_server_path = "./mavsdk_server_linux_x64"
                    if os.path.exists(mavsdk_server_path) and not os.access(mavsdk_server_path, os.X_OK):
                        os.chmod(mavsdk_server_path, 0o755)
            
            cmd = [mavsdk_server_path, "-p", str(self.mavsdk_server_port), self.connection_url]
            self.mavsdk_server_process = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
            )
            
            time.sleep(2)
            return True
        except Exception as e:
            print(f"启动MAVSDK服务器失败: {e}")
            return False
    
    def stop_mavsdk_server(self):
        """停止MAVSDK服务器"""
        print("正在停止MAVSDK服务器...")
        
        # 立即停止连接
        self.connected = False
        self.offboard_started = False  # 重置Offboard状态
        
        # 先清理事件循环中的任务，等待它们正确退出
        if self.data_loop and not self.data_loop.is_closed():
            try:
                print("清理事件循环中的任务...")
                
                def cleanup_tasks():
                    try:
                        # 获取所有任务
                        all_tasks = []
                        try:
                            all_tasks = [task for task in asyncio.all_tasks(self.data_loop) if not task.done()]
                        except RuntimeError:
                            pass
                        
                        print(f"找到 {len(all_tasks)} 个待处理任务")
                        
                        # 取消所有任务
                        for task in all_tasks:
                            if not task.done():
                                task.cancel()
                                print(f"已取消任务: {task.get_name() if hasattr(task, 'get_name') else 'unnamed'}")
                        
                        # 不要立即停止事件循环，让任务有时间清理
                        
                    except Exception as e:
                        print(f"清理任务时出错: {e}")
                
                # 在事件循环中执行清理
                try:
                    self.data_loop.call_soon_threadsafe(cleanup_tasks)
                except RuntimeError:
                    print("事件循环已关闭，跳过任务清理")
                
                # 等待任务完成清理
                import time
                print("等待任务完成清理...")
                time.sleep(1.0)
                
                # 现在停止事件循环
                try:
                    self.data_loop.call_soon_threadsafe(self.data_loop.stop)
                    print("事件循环停止信号已发送")
                except RuntimeError:
                    print("事件循环已关闭")
                
                # 等待事件循环停止
                time.sleep(0.5)
                
                # 关闭事件循环
                try:
                    if not self.data_loop.is_closed():
                        self.data_loop.close()
                        print("事件循环已关闭")
                except Exception as e:
                    print(f"关闭事件循环时出错: {e}")
                
            except Exception as e:
                print(f"清理事件循环时出错: {e}")
                try:
                    if not self.data_loop.is_closed():
                        self.data_loop.close()
                except:
                    pass
        
        # 最后停止MAVSDK服务器进程
        if self.mavsdk_server_process is not None:
            try:
                print("终止MAVSDK服务器进程...")
                os.kill(self.mavsdk_server_process.pid, signal.SIGTERM)
                self.mavsdk_server_process.wait(timeout=2)
                print("MAVSDK服务器进程已终止")
            except:
                try:
                    print("强制终止MAVSDK服务器进程...")
                    os.kill(self.mavsdk_server_process.pid, signal.SIGKILL)
                    print("MAVSDK服务器进程已强制终止")
                except:
                    print("无法终止MAVSDK服务器进程")
            self.mavsdk_server_process = None
        
        print("MAVSDK服务器停止完成")
    
    def connect_px4(self) -> bool:
        """连接到PX4飞控"""
        connect_thread = threading.Thread(target=self._connect_async)
        connect_thread.daemon = True
        connect_thread.start()
        connect_thread.join(timeout=10)
        
        # 连接已在连接线程中完成
        if self.connected:
            print("PX4连接已建立")
        
        return self.connected
    
    def _connect_async(self):
        """异步连接到PX4飞控"""
        # 创建持续运行的事件循环
        self.data_loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.data_loop)
        try:
            self.data_loop.run_until_complete(self._connect())
            # 连接成功后，保持事件循环运行用于控制指令发送
            if self.connected:
                print("保持事件循环运行用于控制指令...")
                # 让事件循环持续运行用于控制指令发送
                print("开始运行事件循环...")
                self.data_loop.run_forever()
        except Exception as e:
            print(f"连接PX4失败: {e}")
            self.connected = False
        # 注意：不在finally中关闭事件循环，让它持续运行
    
    async def _connect(self):
        """异步连接到PX4飞控"""
        connection_stream = None
        try:
            from mavsdk import System
            
            self.drone = System()
            await self.drone.connect(f"http://{self.mavsdk_server_address}:{self.mavsdk_server_port}")
            
            # 等待连接
            print("等待连接...")
            
            # 使用异步流方式等待连接
            connection_stream = self.drone.core.connection_state()
            
            # 设置超时
            start_time = time.time()
            max_wait_time = 30
            
            async for connection_state in connection_stream:
                if connection_state.is_connected:
                    print("已连接!")
                    self.connected = True
                    
                    # 等待飞控数据初始化
                    print("等待飞控数据初始化...")
                    await asyncio.sleep(5)  # 增加等待时间
                    
                    # 验证连接 - 尝试多种数据源
                    health_stream = None
                    battery_stream = None
                    try:
                        # 尝试获取健康状态
                        health_stream = self.drone.telemetry.health()
                        health = await asyncio.wait_for(health_stream.__anext__(), timeout=3.0)
                        print(f"飞控健康状态获取成功: 陀螺仪={health.is_gyrometer_calibration_ok}")
                        
                        # 尝试获取电池信息
                        try:
                            battery_stream = self.drone.telemetry.battery()
                            battery = await asyncio.wait_for(battery_stream.__anext__(), timeout=2.0)
                            print(f"电池信息获取成功: {battery.voltage_v}V")
                        except:
                            print("电池信息获取失败")
                        finally:
                            if battery_stream:
                                try:
                                    await battery_stream.aclose()
                                except:
                                    pass
                            
                    except Exception as e:
                        print(f"飞控数据获取失败: {e}")
                        print("连接已建立但数据通信可能有问题")
                    finally:
                        if health_stream:
                            try:
                                await health_stream.aclose()
                            except:
                                pass
                    
                    break
                
                # 检查超时
                if time.time() - start_time > max_wait_time:
                    print("连接超时")
                    self.connected = False
                    break
                    
        except ImportError:
            print("无法导入MAVSDK，请确保已正确安装")
            self.connected = False
        except Exception as e:
            print(f"连接PX4时出错: {e}")
            self.connected = False
        finally:
            # 确保清理异步流
            if connection_stream:
                try:
                    await connection_stream.aclose()
                except:
                    pass
    
    def is_connected(self) -> bool:
        """检查是否已连接到PX4飞控"""
        return self.connected
    
    def get_drone(self):
        """获取无人机对象"""
        return self.drone
    

    

    

    
    def send_fixed_wing_attitude_command_sync(self, airspeed, pitch_angle, roll_angle, yaw_rate):
        """同步发送固定翼姿态控制命令"""
        if not self.connected or not self.drone or not self.data_loop:
            print("PX4未连接或事件循环未就绪，无法发送固定翼控制指令")
            return False
        
        try:
            # 使用已有的事件循环发送命令
            future = asyncio.run_coroutine_threadsafe(
                self._send_fixed_wing_attitude_async(airspeed, pitch_angle, roll_angle, yaw_rate),
                self.data_loop
            )
            # 等待结果，设置超时
            result = future.result(timeout=3.0)
            return result
        except Exception as e:
            print(f"发送固定翼姿态命令失败: {e}")
            return False
    

    
    async def _send_fixed_wing_attitude_async(self, airspeed, pitch_angle, roll_angle, yaw_rate):
        """异步发送固定翼姿态控制命令"""
        try:
            from mavsdk.offboard import AttitudeRate
            import math
            
            # 应用限制
            airspeed_limited = max(min(airspeed, 30.0), 8.0)  # 固定翼最小8m/s，最大30m/s
            pitch_limited = max(min(pitch_angle, 30.0), -30.0)  # 俯仰角限制±30度
            roll_limited = max(min(roll_angle, 45.0), -45.0)   # 滚转角限制±45度
            yaw_rate_limited = max(min(yaw_rate, 30.0), -30.0) # 偏航率限制±30度/秒
            
            # 将角度转换为弧度
            pitch_rad = pitch_limited * math.pi / 180.0
            roll_rad = roll_limited * math.pi / 180.0
            yaw_rate_rad = yaw_rate_limited * math.pi / 180.0
            
            # 检查并启动Offboard模式
            if not await self._ensure_offboard_mode():
                print("无法确保Offboard模式，跳过固定翼命令发送")
                return False
            
            # 发送姿态控制命令
            try:
                # 对于固定翼，我们使用姿态角速率控制
                # 这里简化处理：将俯仰角转换为俯仰角速率
                pitch_rate = pitch_limited * 0.5  # 简单的比例控制
                pitch_rate_rad = pitch_rate * math.pi / 180.0
                
                # 将横滚角转换为横滚角速率
                roll_rate = roll_limited * 0.3  # 横滚角转换为角速率
                roll_rate_rad = roll_rate * math.pi / 180.0
                
                # 创建AttitudeRate对象，使用位置参数: roll_rad_s, pitch_rad_s, yaw_rad_s, thrust_value
                attitude_rate = AttitudeRate(
                    roll_rate_rad,      # roll_rad_s
                    pitch_rate_rad,     # pitch_rad_s
                    yaw_rate_rad,       # yaw_rad_s
                    0.6                 # thrust_value (60%推力)
                )
                
                await self.drone.offboard.set_attitude_rate(attitude_rate)
                print(f"✅ 固定翼姿态命令发送成功: roll_rate={roll_rate:.2f}°/s, pitch_rate={pitch_rate:.2f}°/s, yaw_rate={yaw_rate_limited:.2f}°/s, thrust=60%")
                return True
                
            except Exception as cmd_error:
                print(f"❌ 固定翼姿态命令发送失败: {cmd_error}")
                return False
            
        except Exception as e:
            print(f"异步发送固定翼姿态命令失败: {e}")
            return False
    
    async def _ensure_offboard_mode(self):
        """确保Offboard模式已启动"""
        try:
            # 检查当前飞行模式，如果是LAND模式则拒绝发送控制命令
            try:
                flight_mode_stream = self.drone.telemetry.flight_mode()
                current_mode = await asyncio.wait_for(flight_mode_stream.__anext__(), timeout=1.0)
                await flight_mode_stream.aclose()
                
                mode_str = str(current_mode).upper()
                if "RTL" in mode_str or "RETURN" in mode_str:
                    print("⚠️ 飞机处于返航模式，拒绝发送控制命令")
                    return False
                    
            except Exception as e:
                print(f"检查飞行模式失败: {e}")
        
        # 如果已经启动过，直接返回
        if self.offboard_started:
            return True
            
        try:
            from mavsdk.offboard import AttitudeRate
            
            # 尝试启动Offboard模式
            try:
                # 发送初始姿态率设定点（固定翼用姿态率控制）
                await self.drone.offboard.set_attitude_rate(
                    AttitudeRate(0.0, 0.0, 0.0, 0.0)
                )
                
                # 启动Offboard模式
                await self.drone.offboard.start()
                print("Offboard模式启动成功")
                self.offboard_started = True
                return True
                
            except Exception as offboard_error:
                error_msg = str(offboard_error)
                if "already" in error_msg.lower():
                    print(f"Offboard已启动: {offboard_error}")
                    self.offboard_started = True
                    return True
                else:
                    print(f"Offboard启动失败: {offboard_error}")
                    return False
            
        except Exception as e:
            print(f"启动Offboard模式失败: {e}")
            return False
    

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

        self.latest_data = {}
        self.data_lock = threading.Lock()
    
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
        # 停止数据收集
        self.connected = False
        if self.data_loop and not self.data_loop.is_closed():
            # 安全地停止事件循环
            self.data_loop.call_soon_threadsafe(self.data_loop.stop)
            # 等待一下让循环停止
            import time
            time.sleep(0.5)
            # 然后关闭循环
            if not self.data_loop.is_closed():
                self.data_loop.close()
        
        if self.mavsdk_server_process is not None:
            try:
                os.kill(self.mavsdk_server_process.pid, signal.SIGTERM)
                self.mavsdk_server_process.wait(timeout=3)
            except:
                try:
                    os.kill(self.mavsdk_server_process.pid, signal.SIGKILL)
                except:
                    pass
            self.mavsdk_server_process = None
    
    def connect_px4(self) -> bool:
        """连接到PX4飞控"""
        connect_thread = threading.Thread(target=self._connect_async)
        connect_thread.daemon = True
        connect_thread.start()
        connect_thread.join(timeout=10)
        
        # 数据收集已经在连接线程中启动，不需要额外的线程
        if self.connected:
            print("数据收集已在连接线程中启动")
        
        return self.connected
    
    def _connect_async(self):
        """异步连接到PX4飞控"""
        # 创建持续运行的事件循环
        self.data_loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.data_loop)
        try:
            self.data_loop.run_until_complete(self._connect())
            # 连接成功后，不关闭事件循环，让它继续运行用于数据收集
            if self.connected:
                print("保持事件循环运行用于数据收集...")
                # 在同一个事件循环中启动数据收集
                self.data_loop.create_task(self._async_data_collection_continuous())
                # 让事件循环持续运行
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
    

    
    async def _async_data_collection_continuous(self):
        """在同一事件循环中持续收集数据"""
        print("开始持续数据收集...")
        
        while self.connected and self.drone:
            try:
                status_data = {}
                
                # 获取电池信息
                try:
                    print("开始获取电池数据...")
                    battery_stream = self.drone.telemetry.battery()
                    battery = await asyncio.wait_for(battery_stream.__anext__(), timeout=2.0)
                    status_data['battery'] = f"{battery.voltage_v:.2f}V ({battery.remaining_percent*100:.1f}%)"
                    print("电池数据获取成功")
                    await battery_stream.aclose()
                except asyncio.TimeoutError:
                    status_data['battery'] = "超时：飞控未发送电池数据"
                    print("电池数据获取超时")
                except Exception as e:
                    status_data['battery'] = f"获取失败: {str(e)[:30]}"
                    print(f"电池数据获取失败: {e}")
                
                # 获取位置信息
                try:
                    print("开始获取位置数据...")
                    position_stream = self.drone.telemetry.position()
                    position = await asyncio.wait_for(position_stream.__anext__(), timeout=2.0)
                    if abs(position.latitude_deg) > 0.001 or abs(position.longitude_deg) > 0.001:
                        status_data['position'] = f"纬度:{position.latitude_deg:.6f}, 经度:{position.longitude_deg:.6f}, 高度:{position.relative_altitude_m:.2f}m"
                    else:
                        status_data['position'] = "GPS未定位或飞控未启动"
                    print("位置数据获取成功")
                    await position_stream.aclose()
                except asyncio.TimeoutError:
                    status_data['position'] = "超时：飞控未发送位置数据"
                    print("位置数据获取超时")
                except Exception as e:
                    status_data['position'] = f"获取失败: {str(e)[:30]}"
                    print(f"位置数据获取失败: {e}")
                
                # 获取姿态信息
                try:
                    print("开始获取姿态数据...")
                    attitude_stream = self.drone.telemetry.attitude_euler()
                    attitude = await asyncio.wait_for(attitude_stream.__anext__(), timeout=2.0)
                    status_data['attitude'] = f"俯仰:{attitude.pitch_deg:.1f}°, 横滚:{attitude.roll_deg:.1f}°, 偏航:{attitude.yaw_deg:.1f}°"
                    print("姿态数据获取成功")
                    await attitude_stream.aclose()
                except asyncio.TimeoutError:
                    status_data['attitude'] = "超时：飞控未发送姿态数据"
                    print("姿态数据获取超时")
                except Exception as e:
                    status_data['attitude'] = f"获取失败: {str(e)[:30]}"
                    print(f"姿态数据获取失败: {e}")
                
                # 获取飞行模式
                try:
                    print("开始获取飞行模式...")
                    flight_mode_stream = self.drone.telemetry.flight_mode()
                    flight_mode = await asyncio.wait_for(flight_mode_stream.__anext__(), timeout=2.0)
                    status_data['flight_mode'] = str(flight_mode)
                    print("飞行模式获取成功")
                    await flight_mode_stream.aclose()
                except asyncio.TimeoutError:
                    status_data['flight_mode'] = "超时：飞控未发送飞行模式数据"
                    print("飞行模式获取超时")
                except Exception as e:
                    status_data['flight_mode'] = f"获取失败: {str(e)[:30]}"
                    print(f"飞行模式获取失败: {e}")
                
                # 获取GPS信息
                try:
                    print("开始获取GPS数据...")
                    gps_stream = self.drone.telemetry.gps_info()
                    gps = await asyncio.wait_for(gps_stream.__anext__(), timeout=2.0)
                    status_data['gps'] = f"卫星数:{gps.num_satellites}, 精度:{gps.fix_type}"
                    print("GPS数据获取成功")
                    await gps_stream.aclose()
                except asyncio.TimeoutError:
                    status_data['gps'] = "超时：飞控未发送GPS数据"
                    print("GPS数据获取超时")
                except Exception as e:
                    status_data['gps'] = f"获取失败: {str(e)[:30]}"
                    print(f"GPS数据获取失败: {e}")
                
                # 获取健康状态
                try:
                    print("开始获取健康状态...")
                    health_stream = self.drone.telemetry.health()
                    health = await asyncio.wait_for(health_stream.__anext__(), timeout=2.0)
                    health_status = []
                    if health.is_gyrometer_calibration_ok:
                        health_status.append("陀螺仪正常")
                    if health.is_accelerometer_calibration_ok:
                        health_status.append("加速度计正常")
                    if health.is_magnetometer_calibration_ok:
                        health_status.append("磁力计正常")
                    status_data['health'] = ", ".join(health_status) if health_status else "校准状态未知"
                    print("健康状态获取成功")
                    await health_stream.aclose()
                except asyncio.TimeoutError:
                    status_data['health'] = "超时：飞控未发送健康状态数据"
                    print("健康状态获取超时")
                except Exception as e:
                    status_data['health'] = f"获取失败: {str(e)[:30]}"
                    print(f"健康状态获取失败: {e}")
                
                # 收集RC通道数据
                try:
                    rc_stream = self.drone.telemetry.rc_status()
                    rc_data = await asyncio.wait_for(rc_stream.__anext__(), timeout=2.0)
                    await rc_stream.aclose()
                    
                    with self.data_lock:
                        self.latest_data['rc_channels'] = rc_data.channel_values_raw
                except asyncio.TimeoutError:
                    pass  # RC数据不是必需的，超时不打印错误
                except Exception as e:
                    pass  # RC数据收集失败也不打印错误，避免日志过多
                
                # 更新缓存数据
                with self.data_lock:
                    self.latest_data = status_data
                    print(f"数据已更新到缓存，共{len(status_data)}项")
                
                # 等待一段时间再次获取
                await asyncio.sleep(3.0)
                
            except Exception as e:
                print(f"数据收集异常: {e}")
                await asyncio.sleep(5.0)
    
    def get_status_data(self):
        """获取飞控状态数据"""
        if not self.connected or not self.drone:
            return None
        
        with self.data_lock:
            return self.latest_data.copy() if self.latest_data else None
    
    def send_velocity_command_sync(self, vx, vy, vz, yaw_rate):
        """同步发送速度控制命令，使用已有的事件循环"""
        if not self.connected or not self.drone or not self.data_loop:
            print("PX4未连接或事件循环未就绪，无法发送控制指令")
            return False
        
        try:
            # 使用已有的事件循环发送命令
            future = asyncio.run_coroutine_threadsafe(
                self._send_velocity_command_async(vx, vy, vz, yaw_rate),
                self.data_loop
            )
            # 等待结果，设置超时
            result = future.result(timeout=3.0)
            return result
        except Exception as e:
            print(f"发送速度命令失败: {e}")
            return False
    
    async def _send_velocity_command_async(self, vx, vy, vz, yaw_rate):
        """异步发送速度控制命令"""
        try:
            from mavsdk.offboard import VelocityBodyYawspeed
            
            # 应用速度限制
            vx_limited = max(min(vx, 30.0), -30.0)
            vy_limited = max(min(vy, 15.0), -15.0)
            vz_limited = max(min(vz, 10.0), -8.0)
            yaw_rate_limited = max(min(yaw_rate, 45.0), -45.0)
            
            # 将角度转换为弧度
            yaw_rate_rad = yaw_rate_limited * 3.14159 / 180.0
            
            # 检查并启动Offboard模式
            if not await self._ensure_offboard_mode():
                print("无法确保Offboard模式，跳过命令发送")
                return False
            
            # 发送速度命令
            try:
                await self.drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(vx_limited, vy_limited, vz_limited, yaw_rate_rad)
                )
                print(f"✅ 速度命令发送成功: vx={vx_limited:.2f}, vy={vy_limited:.2f}, vz={vz_limited:.2f}, yaw_rate={yaw_rate_limited:.2f}°/s")
                return True
                
            except Exception as cmd_error:
                print(f"❌ 速度命令发送失败: {cmd_error}")
                return False
            
        except Exception as e:
            print(f"异步发送速度命令失败: {e}")
            return False
    
    async def _ensure_offboard_mode(self):
        """确保Offboard模式已启动"""
        try:
            from mavsdk.offboard import VelocityBodyYawspeed
            
            # 检查当前飞行模式
            try:
                flight_mode_stream = self.drone.telemetry.flight_mode()
                current_mode = await asyncio.wait_for(flight_mode_stream.__anext__(), timeout=1.0)
                await flight_mode_stream.aclose()
                
                # 如果已经在Offboard模式，直接返回
                if "OFFBOARD" in str(current_mode).upper():
                    print("已在Offboard模式")
                    return True
                    
            except Exception as e:
                print(f"检查飞行模式失败: {e}")
            
            # 尝试启动Offboard模式
            try:
                # 发送初始设定点
                await self.drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
                )
                
                # 启动Offboard模式
                await self.drone.offboard.start()
                print("Offboard模式启动成功")
                return True
                
            except Exception as offboard_error:
                error_msg = str(offboard_error)
                if "UNKNOWN" in error_msg or "already" in error_msg.lower():
                    print(f"Offboard可能已启动: {offboard_error}")
                    return True
                else:
                    print(f"Offboard启动失败: {offboard_error}")
                    return False
            
        except Exception as e:
            print(f"启动Offboard模式失败: {e}")
            return False
    
    def get_rc_channels(self):
        """获取RC通道数据"""
        with self.data_lock:
            return self.latest_data.get('rc_channels', None)
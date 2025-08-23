"""PX4连接器模块 - 负责与PX4飞控通信"""

import os
import time
import platform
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
        self.connection_url = config.get('connection_url_udp', 'udp://172.21.134.227:14540')
        self.mavsdk_server_process = None
        self.drone = None
        self.connected = False
        self.data_loop = None
        self.data_thread = None
        self.latest_data = {}
        self.data_lock = threading.Lock()
    
    def set_connection_url(self, connection_type: str, device: str = None):
        """设置连接URL"""
        if connection_type == 'serial':
            self.connection_url = f'serial://{device}:9600'  # 使用9600波特率，与地面站一致
        else:
            self.connection_url = self.config.get('connection_url_udp', 'udp://172.21.134.227:14540')
    
    def start_mavsdk_server(self) -> bool:
        """启动MAVSDK服务器"""
        if self.mavsdk_server_process is not None:
            return True
        
        try:
            current_dir = os.path.dirname(os.path.abspath(__file__))
            
            # 根据操作系统选择MAVSDK服务器可执行文件
            if platform.system() == "Windows":
                mavsdk_server_path = os.path.join(current_dir, "mavsdk_server_win_x64.exe")
                if not os.path.exists(mavsdk_server_path):
                    mavsdk_server_path = "mavsdk_server_win_x64.exe"
            else:
                # 使用系统安装的MAVSDK服务器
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
            self.data_loop.call_soon_threadsafe(self.data_loop.stop)
        
        if self.mavsdk_server_process is not None:
            if platform.system() == "Windows":
                subprocess.run(["taskkill", "/F", "/T", "/PID", str(self.mavsdk_server_process.pid)])
            else:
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
        
        # 如果连接成功，启动数据收集线程
        if self.connected:
            self.start_data_collection()
        
        return self.connected
    
    def _connect_async(self):
        """异步连接到PX4飞控"""
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(self._connect())
        except Exception as e:
            print(f"连接PX4失败: {e}")
            self.connected = False
        finally:
            loop.close()
    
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
    
    def start_data_collection(self):
        """启动数据收集线程 - 使用简化的同步方式"""
        if self.data_thread is None or not self.data_thread.is_alive():
            print("启动数据收集线程...")
            self.data_thread = threading.Thread(target=self._sync_data_collection_worker, daemon=True)
            self.data_thread.start()
            print("数据收集线程已启动")
    
    def _sync_data_collection_worker(self):
        """同步数据收集工作线程 - 使用同步方式获取真实数据"""
        print("开始同步数据收集...")
        
        # 导入MAVSDK库
        try:
            from mavsdk import System
            import asyncio
        except ImportError:
            print("无法导入MAVSDK，请确保已正确安装")
            return
        
        # 创建一个新的连接实例，避免与主连接冲突
        data_drone = System()
        data_loop = asyncio.new_event_loop()
        
        # 连接到MAVSDK服务器
        try:
            data_loop.run_until_complete(
                data_drone.connect(f"http://{self.mavsdk_server_address}:{self.mavsdk_server_port}")
            )
            print("数据收集线程已连接到MAVSDK服务器")
        except Exception as e:
            print(f"数据收集线程连接MAVSDK服务器失败: {e}")
            return
        
        while self.connected:
            try:
                status_data = {}
                print("正在收集真实飞控数据...")
                
                # 使用同步方式获取数据
                try:
                    # 获取电池信息
                    battery = data_loop.run_until_complete(self._get_battery_info(data_drone))
                    if battery:
                        status_data['battery'] = f"{battery.voltage_v:.2f}V ({battery.remaining_percent:.1f}%)"
                    else:
                        status_data['battery'] = "获取失败"
                    
                    # 获取位置信息
                    position = data_loop.run_until_complete(self._get_position(data_drone))
                    if position:
                        status_data['position'] = f"纬度:{position.latitude_deg:.6f}, 经度:{position.longitude_deg:.6f}, 高度:{position.relative_altitude_m:.2f}m"
                    else:
                        status_data['position'] = "获取失败"
                    
                    # 获取姿态信息
                    attitude = data_loop.run_until_complete(self._get_attitude(data_drone))
                    if attitude:
                        status_data['attitude'] = f"俯仰:{attitude.pitch_deg:.1f}°, 横滚:{attitude.roll_deg:.1f}°, 偏航:{attitude.yaw_deg:.1f}°"
                    else:
                        status_data['attitude'] = "获取失败"
                    
                    # 获取飞行模式
                    flight_mode = data_loop.run_until_complete(self._get_flight_mode(data_drone))
                    if flight_mode:
                        status_data['flight_mode'] = str(flight_mode)
                    else:
                        status_data['flight_mode'] = "获取失败"
                    
                    # 获取GPS信息
                    gps = data_loop.run_until_complete(self._get_gps_info(data_drone))
                    if gps:
                        status_data['gps'] = f"卫星数:{gps.num_satellites}, 精度:{gps.fix_type}"
                    else:
                        status_data['gps'] = "获取失败"
                    
                    # 获取健康状态
                    health = data_loop.run_until_complete(self._get_health(data_drone))
                    if health:
                        health_status = []
                        if health.is_gyrometer_calibration_ok:
                            health_status.append("陀螺仪正常")
                        if health.is_accelerometer_calibration_ok:
                            health_status.append("加速度计正常")
                        if health.is_magnetometer_calibration_ok:
                            health_status.append("磁力计正常")
                        status_data['health'] = ", ".join(health_status) if health_status else "校准状态未知"
                    else:
                        status_data['health'] = "获取失败"
                    
                    print("真实数据收集成功")
                    
                except Exception as e:
                    print(f"真实数据收集失败: {e}")
                    import traceback
                    print(f"异常堆栈: {traceback.format_exc()}")
                    status_data = {
                        'battery': f"获取失败: {str(e)[:20]}",
                        'position': "获取失败", 
                        'attitude': "获取失败",
                        'flight_mode': "获取失败",
                        'gps': "获取失败",
                        'health': "获取失败"
                    }
                
                # 更新缓存数据
                with self.data_lock:
                    self.latest_data = status_data
                    print(f"数据已更新到缓存，共{len(status_data)}项")
                
                # 等待一段时间再次获取
                time.sleep(3.0)
                
            except Exception as e:
                print(f"数据收集异常: {e}")
                import traceback
                print(f"异常堆栈: {traceback.format_exc()}")
                time.sleep(5.0)  # 出错时等待更长时间
    
    async def _get_battery_info(self, drone):
        """获取电池信息"""
        battery_stream = None
        try:
            battery_stream = drone.telemetry.battery()
            battery = await asyncio.wait_for(battery_stream.__anext__(), timeout=2.0)
            return battery
        except Exception as e:
            print(f"获取电池信息失败: {e}")
            return None
        finally:
            # 确保流被正确关闭，即使发生异常
            if battery_stream:
                try:
                    await battery_stream.aclose()
                except Exception as e:
                    print(f"关闭电池流失败: {e}")
    
    async def _get_position(self, drone):
        """获取位置信息"""
        position_stream = None
        try:
            position_stream = drone.telemetry.position()
            position = await asyncio.wait_for(position_stream.__anext__(), timeout=2.0)
            return position
        except Exception as e:
            print(f"获取位置信息失败: {e}")
            return None
        finally:
            if position_stream:
                try:
                    await position_stream.aclose()
                except Exception as e:
                    print(f"关闭位置流失败: {e}")
    
    async def _get_attitude(self, drone):
        """获取姿态信息"""
        attitude_stream = None
        try:
            attitude_stream = drone.telemetry.attitude_euler()
            attitude = await asyncio.wait_for(attitude_stream.__anext__(), timeout=2.0)
            return attitude
        except Exception as e:
            print(f"获取姿态信息失败: {e}")
            return None
        finally:
            if attitude_stream:
                try:
                    await attitude_stream.aclose()
                except Exception as e:
                    print(f"关闭姿态流失败: {e}")
    
    async def _get_flight_mode(self, drone):
        """获取飞行模式"""
        flight_mode_stream = None
        try:
            flight_mode_stream = drone.telemetry.flight_mode()
            flight_mode = await asyncio.wait_for(flight_mode_stream.__anext__(), timeout=2.0)
            return flight_mode
        except Exception as e:
            print(f"获取飞行模式失败: {e}")
            return None
        finally:
            if flight_mode_stream:
                try:
                    await flight_mode_stream.aclose()
                except Exception as e:
                    print(f"关闭飞行模式流失败: {e}")
    
    async def _get_gps_info(self, drone):
        """获取GPS信息"""
        gps_stream = None
        try:
            gps_stream = drone.telemetry.gps_info()
            gps = await asyncio.wait_for(gps_stream.__anext__(), timeout=2.0)
            return gps
        except Exception as e:
            print(f"获取GPS信息失败: {e}")
            return None
        finally:
            if gps_stream:
                try:
                    await gps_stream.aclose()
                except Exception as e:
                    print(f"关闭GPS流失败: {e}")
    
    async def _get_health(self, drone):
        """获取健康状态"""
        health_stream = None
        try:
            health_stream = drone.telemetry.health()
            health = await asyncio.wait_for(health_stream.__anext__(), timeout=2.0)
            return health
        except Exception as e:
            print(f"获取健康状态失败: {e}")
            return None
        finally:
            if health_stream:
                try:
                    await health_stream.aclose()
                except Exception as e:
                    print(f"关闭健康状态流失败: {e}")
    
    async def _continuous_data_collection(self):
        """持续数据收集"""
        print("开始持续数据收集...")
        print(f"当前事件循环: {asyncio.get_event_loop()}")
        print(f"事件循环是否关闭: {asyncio.get_event_loop().is_closed()}")
        print(f"无人机对象: {self.drone}")
        print(f"连接状态: {self.connected}")
        
        # 等待一段时间确保连接稳定
        await asyncio.sleep(3.0)
        
        while self.connected and self.drone:
            try:
                status_data = {}
                print("正在收集飞控数据...")
                print(f"循环中事件循环状态: {asyncio.get_event_loop().is_closed()}")
                
                # 获取电池信息
                try:
                    print("开始获取电池数据...")
                    battery_stream = self.drone.telemetry.battery()
                    print(f"电池流对象: {battery_stream}")
                    battery = await asyncio.wait_for(battery_stream.__anext__(), timeout=2.0)
                    status_data['battery'] = f"{battery.voltage_v:.2f}V ({battery.remaining_percent:.1f}%)"
                    await battery_stream.aclose()
                    print(f"电池数据获取成功: {status_data['battery']}")
                except Exception as e:
                    status_data['battery'] = f"获取失败: {str(e)[:30]}"
                    print(f"电池数据获取失败: {e}")
                    import traceback
                    print(f"电池数据异常堆栈: {traceback.format_exc()}")
                
                # 获取位置信息
                try:
                    position_stream = self.drone.telemetry.position()
                    position = await asyncio.wait_for(position_stream.__anext__(), timeout=2.0)
                    status_data['position'] = f"纬度:{position.latitude_deg:.6f}, 经度:{position.longitude_deg:.6f}, 高度:{position.relative_altitude_m:.2f}m"
                    await position_stream.aclose()
                    print(f"位置数据获取成功")
                except Exception as e:
                    status_data['position'] = f"获取失败: {str(e)[:30]}"
                    print(f"位置数据获取失败: {e}")
                
                # 获取姿态信息
                try:
                    attitude_stream = self.drone.telemetry.attitude_euler()
                    attitude = await asyncio.wait_for(attitude_stream.__anext__(), timeout=2.0)
                    status_data['attitude'] = f"俯仰:{attitude.pitch_deg:.1f}°, 横滚:{attitude.roll_deg:.1f}°, 偏航:{attitude.yaw_deg:.1f}°"
                    await attitude_stream.aclose()
                    print(f"姿态数据获取成功")
                except Exception as e:
                    status_data['attitude'] = f"获取失败: {str(e)[:30]}"
                    print(f"姿态数据获取失败: {e}")
                
                # 获取飞行模式
                try:
                    flight_mode_stream = self.drone.telemetry.flight_mode()
                    flight_mode = await asyncio.wait_for(flight_mode_stream.__anext__(), timeout=2.0)
                    status_data['flight_mode'] = str(flight_mode)
                    await flight_mode_stream.aclose()
                    print(f"飞行模式获取成功: {status_data['flight_mode']}")
                except Exception as e:
                    status_data['flight_mode'] = f"获取失败: {str(e)[:30]}"
                    print(f"飞行模式获取失败: {e}")
                
                # 获取GPS信息
                try:
                    gps_stream = self.drone.telemetry.gps_info()
                    gps = await asyncio.wait_for(gps_stream.__anext__(), timeout=2.0)
                    status_data['gps'] = f"卫星数:{gps.num_satellites}, 精度:{gps.fix_type}"
                    await gps_stream.aclose()
                    print(f"GPS数据获取成功")
                except Exception as e:
                    status_data['gps'] = f"获取失败: {str(e)[:30]}"
                    print(f"GPS数据获取失败: {e}")
                
                # 获取健康状态
                try:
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
                    await health_stream.aclose()
                    print(f"健康状态获取成功")
                except Exception as e:
                    status_data['health'] = f"获取失败: {str(e)[:30]}"
                    print(f"健康状态获取失败: {e}")
                
                # 更新缓存数据
                with self.data_lock:
                    self.latest_data = status_data
                    print(f"数据已更新到缓存，共{len(status_data)}项")
                
                # 等待一段时间再次获取
                await asyncio.sleep(3.0)
                
            except Exception as e:
                print(f"数据收集异常: {e}")
                import traceback
                print(f"异常堆栈: {traceback.format_exc()}")
                await asyncio.sleep(5.0)  # 出错时等待更长时间
    
    def get_status_data(self):
        """获取飞控状态数据"""
        if not self.connected or not self.drone:
            return None
        
        with self.data_lock:
            return self.latest_data.copy() if self.latest_data else None

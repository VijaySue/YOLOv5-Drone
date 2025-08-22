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

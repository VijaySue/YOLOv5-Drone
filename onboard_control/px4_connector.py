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
            self.connection_url = f'serial://{device}:115200'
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
        try:
            from mavsdk import System
            
            self.drone = System()
            await self.drone.connect(f"http://{self.mavsdk_server_address}:{self.mavsdk_server_port}")
            
            # 等待连接
            print("等待连接...")
            connection_task = None
            try:
                # 创建一个任务来监听连接状态
                connection_task = asyncio.create_task(self._monitor_connection())
                # 等待任务完成或超时
                await asyncio.wait_for(connection_task, timeout=10.0)
                return
            except asyncio.TimeoutError:
                print("连接超时")
                if connection_task:
                    connection_task.cancel()
                    try:
                        await connection_task
                    except asyncio.CancelledError:
                        pass
            except Exception as e:
                print(f"检查连接状态时出错: {e}")
                if connection_task:
                    connection_task.cancel()
                    try:
                        await connection_task
                    except asyncio.CancelledError:
                        pass
            
            self.connected = False
        except ImportError:
            print("无法导入MAVSDK，请确保已正确安装")
            self.connected = False
        except Exception as e:
            print(f"连接PX4时出错: {e}")
            self.connected = False
    
    async def _monitor_connection(self):
        """监控连接状态"""
        try:
            async for state in self.drone.core.connection_state():
                if state.is_connected:
                    print("已连接!")
                    self.connected = True
                    return
        except Exception as e:
            print(f"监控连接状态时出错: {e}")
            self.connected = False
    
    def is_connected(self) -> bool:
        """检查是否已连接到PX4飞控"""
        return self.connected
    
    def get_drone(self):
        """获取无人机对象"""
        return self.drone

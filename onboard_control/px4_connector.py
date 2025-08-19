"""
PX4连接器模块 - 负责与PX4飞控通信

此模块提供与PX4飞控通信的功能，包括启动MAVSDK服务器、连接到PX4飞控、
发送控制命令等。支持串口和UDP两种连接方式。
"""

import os
import sys
import time
import platform
import subprocess
import threading
import signal
import asyncio
from typing import Optional, Dict, Any

class PX4Connector:
    """PX4连接器类，负责与PX4飞控通信"""
    
    def __init__(self, config: Dict[str, Any]):
        """
        初始化PX4连接器
        
        Args:
            config: 配置字典，包含PX4连接相关配置
        """
        # 保存配置
        self.config = config
        
        # MAVSDK服务器地址和端口
        self.mavsdk_server_address = config.get('mavsdk_server_address', 'localhost')
        self.mavsdk_server_port = config.get('mavsdk_server_port', 50051)
        
        # 连接URL
        self.connection_url = config.get('connection_url_udp', 'udp://172.21.134.227:14540')
        
        # MAVSDK服务器进程
        self.mavsdk_server_process = None
        
        # 无人机对象
        self.drone = None
        
        # 连接状态
        self.connected = False
    
    def set_connection_url(self, connection_type: str, device: str = None):
        """
        设置连接URL
        
        Args:
            connection_type: 连接类型，'serial'或'udp'
            device: 设备名称，如'COM3'或'/dev/ttyACM0'
        """
        if connection_type == 'serial':
            if platform.system() == "Windows":
                # Windows系统
                self.connection_url = f'serial://{device}:115200'
            else:
                # Linux系统
                self.connection_url = f'serial://{device}:115200'
        else:
            # UDP连接
            self.connection_url = self.config.get('connection_url_udp', 'udp://172.21.134.227:14540')
    
    def start_mavsdk_server(self) -> bool:
        """
        启动MAVSDK服务器
        
        Returns:
            bool: 是否成功启动
        """
        # 如果已经启动，则返回
        if self.mavsdk_server_process is not None:
            return True
        
        try:
            # 获取当前目录
            current_dir = os.path.dirname(os.path.abspath(__file__))
            
            # 根据操作系统选择MAVSDK服务器可执行文件
            if platform.system() == "Windows":
                mavsdk_server_path = os.path.join(current_dir, "mavsdk_server_win_x64.exe")
                if not os.path.exists(mavsdk_server_path):
                    mavsdk_server_path = "mavsdk_server_win_x64.exe"
            else:
                mavsdk_server_path = os.path.join(current_dir, "mavsdk_server_linux_x64")
                if not os.path.exists(mavsdk_server_path):
                    mavsdk_server_path = "./mavsdk_server_linux_x64"
                    
                    # 检查是否有执行权限，如果没有则添加
                    if os.path.exists(mavsdk_server_path) and not os.access(mavsdk_server_path, os.X_OK):
                        os.chmod(mavsdk_server_path, 0o755)
            
            # 构建命令
            cmd = [
                mavsdk_server_path,
                "-p", str(self.mavsdk_server_port),
                self.connection_url
            ]
            
            # 启动MAVSDK服务器
            self.mavsdk_server_process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True
            )
            
            # 等待服务器启动
            time.sleep(2)
            
            return True
        except Exception as e:
            print(f"启动MAVSDK服务器失败: {e}")
            return False
    
    def stop_mavsdk_server(self):
        """停止MAVSDK服务器"""
        if self.mavsdk_server_process is not None:
            # 在Windows上使用taskkill终止进程
            if platform.system() == "Windows":
                subprocess.run(["taskkill", "/F", "/T", "/PID", str(self.mavsdk_server_process.pid)])
            else:
                # 在Linux上使用kill终止进程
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
        """
        连接到PX4飞控
        
        Returns:
            bool: 是否成功连接
        """
        # 创建连接线程
        connect_thread = threading.Thread(target=self._connect_async)
        connect_thread.daemon = True
        connect_thread.start()
        
        # 等待连接完成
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
        from mavsdk import System
        
        # 创建无人机对象
        self.drone = System()
        
        # 连接到MAVSDK服务器
        await self.drone.connect(f"http://{self.mavsdk_server_address}:{self.mavsdk_server_port}")
        
        # 等待连接
        for _ in range(10):
            if await self.drone.core.connection_state():
                self.connected = True
                return
            await asyncio.sleep(0.5)
        
        self.connected = False
    
    def is_connected(self) -> bool:
        """
        检查是否已连接到PX4飞控
        
        Returns:
            bool: 是否已连接
        """
        return self.connected
    
    def get_drone(self):
        """
        获取无人机对象
        
        Returns:
            System: MAVSDK System对象
        """
        return self.drone
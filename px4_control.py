import asyncio
from mavsdk import System
from mavsdk.offboard import (OffboardError, VelocityBodyYawspeed)
import time

class PX4Controller:
    def __init__(self, mavsdk_server_address="localhost", mavsdk_server_port=50051):
        """初始化PX4控制器
        
        Args:
            mavsdk_server_address: MAVSDK服务器地址，默认为localhost
            mavsdk_server_port: MAVSDK服务器端口，默认为50051
        """
        # 使用指定的MAVSDK服务器
        self.drone = System(mavsdk_server_address=mavsdk_server_address, port=mavsdk_server_port)
        # 尝试使用不同的连接方式
        # 1. 使用WSL的IP地址和端口14580（PX4的本地端口）
        self.connection_address = "udpout://172.21.134.227:14580"  # 连接到PX4的本地端口
        self.is_connected = False
        self.is_armed = False
        self.is_offboard = False
        self.command_interval = 0.2  # 增加命令间隔，减轻通信负担
    
    async def connect(self):
        """连接到PX4飞控"""
        print(f"[PX4] 正在通过MAVSDK服务器连接到飞控: {self.connection_address}")
        
        try:
            # 检查MAVSDK服务器是否可用
            print(f"[PX4] 检查MAVSDK服务器是否可用: {self.drone._mavsdk_server_address}:{self.drone._port}")
            
            # 使用超短的超时时间连接到MAVSDK服务器
            connect_timeout = 5  # 5秒超时
            try:
                print("[PX4] 尝试连接到MAVSDK服务器...")
                await asyncio.wait_for(self.drone.connect(), timeout=connect_timeout)
                print("[PX4] MAVSDK服务器连接成功")
            except asyncio.TimeoutError:
                print(f"[PX4] 连接MAVSDK服务器超时 ({connect_timeout}秒)")
                print("[PX4] 请确保MAVSDK服务器已启动并且端口正确")
                print("[PX4] 命令示例: .\\mavsdk_server_win_x64.exe -p 50051 udp://172.21.134.227:14540")
                self.is_connected = False
                return False
            except Exception as e:
                print(f"[PX4] 连接MAVSDK服务器失败: {e}")
                self.is_connected = False
                return False
            
            # 设置连接PX4的超时
            connection_timeout = 10  # 10秒超时
            connection_start_time = time.time()
            
            print("[PX4] 等待飞控连接...")
            connection_established = False
            
            while time.time() - connection_start_time < connection_timeout:
                try:
                    # 尝试获取连接状态
                    print("[PX4] 检查连接状态...")
                    state_task = asyncio.create_task(self._get_connection_state())
                    state = await asyncio.wait_for(state_task, timeout=2.0)
                    
                    if state and state.is_connected:
                        print("[PX4] 飞控已连接!")
                        self.is_connected = True
                        connection_established = True
                        break
                    else:
                        print("[PX4] 等待飞控连接中...")
                    
                    # 短暂等待后再次尝试
                    await asyncio.sleep(1)
                    
                except asyncio.TimeoutError:
                    print("[PX4] 获取连接状态超时，重试...")
                except Exception as e:
                    print(f"[PX4] 获取连接状态时出错: {e}")
                    await asyncio.sleep(1)
            
            if not connection_established:
                print(f"[PX4] 连接超时! 请检查:")
                print(f"  1. PX4是否已在WSL中运行")
                print(f"  2. 是否已设置并保存广播参数:")
                print(f"     param set MAV_0_BROADCAST 1")
                print(f"     param set MAV_1_BROADCAST 1")
                print(f"     param save")
                print(f"     shutdown")
                print(f"     然后重新启动PX4")
                print(f"  3. 连接地址是否正确: {self.connection_address}")
                print(f"  4. Windows防火墙是否允许UDP端口14540的通信")
                print(f"  5. 检查PX4日志中是否有 'MAVLink only on localhost' 的警告")
                self.is_connected = False
                return False
            
            return self.is_connected
            
        except Exception as e:
            print(f"[PX4] 连接错误: {e}")
            self.is_connected = False
            return False
    
    async def _get_connection_state(self):
        """获取连接状态"""
        try:
            async for state in self.drone.core.connection_state():
                return state
        except Exception as e:
            print(f"[PX4] 获取连接状态异常: {e}")
            return None
        
        # 等待飞控状态
        print("[PX4] 获取飞控状态...")
        async for health in self.drone.telemetry.health():
            if health.is_armable:
                print("[PX4] 飞控已就绪，可以解锁")
                break
    
    async def arm(self):
        """解锁无人机"""
        if not self.is_connected:
            print("[PX4] 未连接到飞控，无法解锁")
            return False
        
        print("[PX4] 解锁中...")
        try:
            await self.drone.action.arm()
            self.is_armed = True
            print("[PX4] 解锁成功!")
            return True
        except Exception as e:
            print(f"[PX4] 解锁失败: {e}")
            return False
    
    async def takeoff(self):
        """起飞"""
        if not self.is_armed:
            print("[PX4] 未解锁，无法起飞")
            return False
        
        print("[PX4] 起飞中...")
        try:
            await self.drone.action.takeoff()
            print("[PX4] 起飞成功!")
            return True
        except Exception as e:
            print(f"[PX4] 起飞失败: {e}")
            return False
    
    async def check_flight_mode(self):
        """检查当前飞行模式并更新状态"""
        try:
            async for flight_mode in self.drone.telemetry.flight_mode():
                # 检查是否为Offboard模式
                if str(flight_mode) == "OFFBOARD":
                    if not self.is_offboard:
                        print("[PX4] 检测到飞控已处于Offboard模式")
                        self.is_offboard = True
                    return "OFFBOARD"
                else:
                    print(f"[PX4] 当前飞行模式: {flight_mode}")
                    return str(flight_mode)
        except Exception as e:
            print(f"[PX4] 获取飞行模式失败: {e}")
            return None

    async def start_offboard(self):
        """启动Offboard模式"""
        # 首先检查当前模式
        current_mode = await self.check_flight_mode()
        if current_mode == "OFFBOARD":
            print("[PX4] 飞控已处于Offboard模式")
            self.is_offboard = True
            return True
            
        if not self.is_armed:
            print("[PX4] 未解锁，无法启动Offboard模式")
            return False
        
        print("[PX4] 准备启动Offboard模式...")
        
        # 发送一个初始设定点
        await self.drone.offboard.set_velocity_body(
            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
        
        try:
            await self.drone.offboard.start()
            self.is_offboard = True
            print("[PX4] Offboard模式已启动!")
            return True
        except OffboardError as e:
            # 如果失败，再次检查当前模式
            current_mode = await self.check_flight_mode()
            if current_mode == "OFFBOARD":
                print("[PX4] 飞控已处于Offboard模式")
                self.is_offboard = True
                return True
            else:
                print(f"[PX4] 启动Offboard模式失败: {e}")
                return False
    
    async def send_velocity_command(self, vx, vy, vz, yaw_rate):
        """发送速度控制命令
        
        Args:
            vx: 前进速度 (m/s)，正值前进，负值后退
            vy: 横向速度 (m/s)，正值向右，负值向左
            vz: 垂直速度 (m/s)，正值下降，负值上升
            yaw_rate: 偏航角速率 (deg/s)，正值顺时针，负值逆时针
        """
        if not self.is_offboard:
            print("[PX4] 未启动Offboard模式，无法发送控制命令")
            return False
        
        try:
            # 固定翼飞机需要更高的速度限制
            vx = max(min(vx, 30.0), -30.0)  # 增加最大速度至30m/s
            vy = max(min(vy, 15.0), -15.0)  # 横向速度限制为15m/s
            vz = max(min(vz, 10.0), -8.0)   # 垂直速度大幅提高
            yaw_rate = max(min(yaw_rate, 45.0), -45.0)  # 增加角速度限制
            
            # 将角度转换为弧度
            yaw_rate_rad = yaw_rate * 3.14159 / 180.0
            
            await self.drone.offboard.set_velocity_body(
                VelocityBodyYawspeed(vx, vy, vz, yaw_rate_rad))
            
            # 添加短暂延迟，减轻通信压力
            await asyncio.sleep(0.05)
            return True
        except Exception as e:
            print(f"[PX4] 发送控制命令失败: {e}")
            return False
    
    async def land(self):
        """降落"""
        print("[PX4] 正在降落...")
        try:
            await self.drone.action.land()
            print("[PX4] 已发送降落命令")
            return True
        except Exception as e:
            print(f"[PX4] 降落失败: {e}")
            return False
    
    async def return_to_launch(self):
        """返航"""
        print("[PX4] 正在返航...")
        try:
            await self.drone.action.return_to_launch()
            print("[PX4] 已发送返航命令")
            return True
        except Exception as e:
            print(f"[PX4] 返航失败: {e}")
            return False

# 测试代码
async def test_px4_control():
    """测试PX4控制功能"""
    controller = PX4Controller()
    await controller.connect()
    
    # 解锁
    if await controller.arm():
        # 起飞
        if await controller.takeoff():
            # 等待起飞完成
            print("[测试] 等待5秒...")
            await asyncio.sleep(5)
            
            # 启动Offboard模式
            if await controller.start_offboard():
                # 前进
                print("[测试] 前进1m/s，持续3秒")
                await controller.send_velocity_command(1.0, 0.0, 0.0, 0.0)
                await asyncio.sleep(3)
                
                # 向右
                print("[测试] 向右1m/s，持续3秒")
                await controller.send_velocity_command(0.0, 1.0, 0.0, 0.0)
                await asyncio.sleep(3)
                
                # 旋转
                print("[测试] 顺时针旋转30度/秒，持续3秒")
                await controller.send_velocity_command(0.0, 0.0, 0.0, 30.0)
                await asyncio.sleep(3)
                
                # 停止
                print("[测试] 停止")
                await controller.send_velocity_command(0.0, 0.0, 0.0, 0.0)
                await asyncio.sleep(1)
            
            # 返航
            await controller.return_to_launch()
            
            # 等待返航
            print("[测试] 等待返航...")
            await asyncio.sleep(10)
    
    print("[测试] 测试完成")

if __name__ == "__main__":
    # 运行测试
    asyncio.run(test_px4_control())
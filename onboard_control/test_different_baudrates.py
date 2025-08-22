#!/usr/bin/env python3
"""测试不同波特率和串口设备的连接"""

import asyncio
import subprocess
import time
import os
import signal

async def test_connection(device, baudrate):
    """测试特定设备和波特率的连接"""
    print(f"\n{'='*50}")
    print(f"测试设备: {device}, 波特率: {baudrate}")
    print(f"{'='*50}")
    
    mavsdk_server_path = "/usr/local/lib/python3.8/dist-packages/mavsdk/bin/mavsdk_server"
    connection_url = f"serial://{device}:{baudrate}"
    server_port = 50051
    
    server_process = None
    
    try:
        # 启动MAVSDK服务器
        print(f"启动MAVSDK服务器: {connection_url}")
        server_process = subprocess.Popen(
            [mavsdk_server_path, "-p", str(server_port), connection_url],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True
        )
        
        # 等待服务器启动
        time.sleep(3)
        
        # 尝试连接
        from mavsdk import System
        drone = System()
        await drone.connect(system_address=f"http://localhost:{server_port}")
        
        # 检查连接状态
        connection_found = False
        for i in range(5):  # 减少等待时间
            try:
                async for state in drone.core.connection_state():
                    print(f"   连接状态: is_connected={state.is_connected}")
                    if state.is_connected:
                        connection_found = True
                    break
            except Exception as e:
                print(f"   检查连接状态时出错: {e}")
            
            if connection_found:
                break
                
            await asyncio.sleep(1)
        
        if connection_found:
            print("   ✅ 飞控连接成功!")
            
            # 检查多种飞控数据
            data_received = False
            
            # 1. 尝试获取飞控版本信息
            try:
                version_info = await drone.info.get_version()
                print(f"   飞控版本: {version_info}")
                data_received = True
            except Exception as e:
                print(f"   获取版本信息失败: {e}")
            
            # 2. 尝试获取飞控ID
            try:
                flight_info = await drone.info.get_flight_information()
                print(f"   飞行信息: {flight_info}")
                data_received = True
            except Exception as e:
                print(f"   获取飞行信息失败: {e}")
            
            # 3. 尝试获取电池信息（即使没电池也能看到状态）
            try:
                async for battery in drone.telemetry.battery():
                    voltage = battery.voltage_v if hasattr(battery, 'voltage_v') else 0.0
                    remaining = battery.remaining_percent if hasattr(battery, 'remaining_percent') else 0.0
                    print(f"   电池信息: {remaining*100:.1f}% ({voltage:.2f}V)")
                    break
            except Exception as e:
                print(f"   获取电池信息失败: {e}")
            
            # 4. 尝试获取飞行模式
            try:
                async for flight_mode in drone.telemetry.flight_mode():
                    print(f"   飞行模式: {flight_mode}")
                    data_received = True
                    break
            except Exception as e:
                print(f"   获取飞行模式失败: {e}")
            
            # 5. 尝试获取健康状态
            try:
                async for health in drone.telemetry.health():
                    print(f"   健康状态: 陀螺仪={health.is_gyrometer_calibration_ok}, 加速度计={health.is_accelerometer_calibration_ok}")
                    print(f"             磁力计={health.is_magnetometer_calibration_ok}, GPS={health.is_global_position_ok}")
                    print(f"             本地位置={health.is_local_position_ok}, 遥控器={health.is_armable}")
                    data_received = True
                    break
            except Exception as e:
                print(f"   获取健康状态失败: {e}")
            
            # 6. 尝试获取GPS信息
            try:
                async for gps_info in drone.telemetry.gps_info():
                    print(f"   GPS信息: 卫星数={gps_info.num_satellites}, 精度={gps_info.fix_type}")
                    data_received = True
                    break
            except Exception as e:
                print(f"   获取GPS信息失败: {e}")
            
            # 7. 尝试获取姿态信息
            try:
                async for attitude in drone.telemetry.attitude_euler():
                    print(f"   姿态信息: 俯仰={attitude.pitch_deg:.2f}°, 横滚={attitude.roll_deg:.2f}°, 偏航={attitude.yaw_deg:.2f}°")
                    data_received = True
                    break
            except Exception as e:
                print(f"   获取姿态信息失败: {e}")
            
            # 8. 尝试获取位置信息
            try:
                async for position in drone.telemetry.position():
                    print(f"   位置信息: 纬度={position.latitude_deg:.6f}, 经度={position.longitude_deg:.6f}")
                    print(f"             高度={position.absolute_altitude_m:.2f}m, 相对高度={position.relative_altitude_m:.2f}m")
                    data_received = True
                    break
            except Exception as e:
                print(f"   获取位置信息失败: {e}")
            
            # 9. 尝试获取速度信息
            try:
                async for velocity in drone.telemetry.velocity_ned():
                    print(f"   速度信息: 北={velocity.north_m_s:.2f}m/s, 东={velocity.east_m_s:.2f}m/s, 下={velocity.down_m_s:.2f}m/s")
                    data_received = True
                    break
            except Exception as e:
                print(f"   获取速度信息失败: {e}")
            
            # 10. 尝试获取遥控器信息
            try:
                async for rc_status in drone.telemetry.rc_status():
                    print(f"   遥控器状态: 可用={rc_status.is_available}, 信号强度={rc_status.signal_strength_percent}%")
                    data_received = True
                    break
            except Exception as e:
                print(f"   获取遥控器状态失败: {e}")
            
            # 11. 尝试获取解锁状态
            try:
                async for armed in drone.telemetry.armed():
                    print(f"   解锁状态: {'已解锁' if armed else '未解锁'}")
                    data_received = True
                    break
            except Exception as e:
                print(f"   获取解锁状态失败: {e}")
            
            # 12. 尝试获取在地状态（添加超时）
            try:
                timeout_task = asyncio.create_task(asyncio.sleep(2))  # 2秒超时
                in_air_task = asyncio.create_task(self._get_in_air_status(drone))
                
                done, pending = await asyncio.wait(
                    [timeout_task, in_air_task], 
                    return_when=asyncio.FIRST_COMPLETED
                )
                
                # 取消未完成的任务
                for task in pending:
                    task.cancel()
                
                if in_air_task in done:
                    in_air = await in_air_task
                    print(f"   飞行状态: {'在空中' if in_air else '在地面'}")
                    data_received = True
                else:
                    print(f"   获取飞行状态超时")
            except Exception as e:
                print(f"   获取飞行状态失败: {e}")
            
            if data_received:
                print("   ✅ 飞控数据通信正常，连接配置正确!")
                return True
            else:
                print("   ⚠️ 无法获取飞控数据，可能需要检查飞控状态")
        else:
            print("   ❌ 未检测到飞控连接")
            
    except Exception as e:
        print(f"   ❌ 连接失败: {e}")
    
    finally:
        # 关闭MAVSDK服务器
        if server_process:
            try:
                os.kill(server_process.pid, signal.SIGTERM)
                server_process.wait(timeout=3)
            except:
                try:
                    os.kill(server_process.pid, signal.SIGKILL)
                except:
                    pass
    
    return False

async def main():
    """主测试函数"""
    print("开始测试不同波特率和串口设备...")
    
    # 测试配置列表
    test_configs = [
        ("/dev/ttyACM0", 9600),    # 你提到的9600波特率
        ("/dev/ttyACM1", 9600),    # 另一个串口设备
        ("/dev/ttyACM0", 57600),   # 常用波特率
        ("/dev/ttyACM1", 57600),
        ("/dev/ttyACM0", 115200),  # 原来的波特率
        ("/dev/ttyACM1", 115200),
        ("/dev/ttyACM0", 921600),  # 高速波特率
        ("/dev/ttyACM1", 921600),
    ]
    
    successful_configs = []
    
    for device, baudrate in test_configs:
        success = await test_connection(device, baudrate)
        if success:
            successful_configs.append((device, baudrate))
            print(f"\n🎉 成功配置: {device} @ {baudrate}")
        
        # 在测试之间稍作等待
        await asyncio.sleep(2)
    
    print(f"\n{'='*60}")
    print(f"📊 测试结果汇总:")
    print(f"{'='*60}")
    
    if successful_configs:
        print(f"✅ 找到 {len(successful_configs)} 个成功的配置:")
        for i, (device, baudrate) in enumerate(successful_configs, 1):
            print(f"   {i}. {device} @ {baudrate} 波特率")
        
        # 推荐第一个成功的配置
        recommended_device, recommended_baudrate = successful_configs[0]
        print(f"\n🏆 推荐使用配置 (第一个成功的):")
        print(f"   设备: {recommended_device}")
        print(f"   波特率: {recommended_baudrate}")
        print(f"   连接URL: serial://{recommended_device}:{recommended_baudrate}")
        
        # 更新配置文件建议
        print(f"\n🛠️ 建议更新配置:")
        print(f"1. 修改 diagnose_connection.py 中的连接URL为: serial://{recommended_device}:{recommended_baudrate}")
        print(f"2. 修改 px4_connector.py 中的连接URL为: serial://{recommended_device}:{recommended_baudrate}")
        print(f"3. 重新运行主程序测试")
        
        if len(successful_configs) > 1:
            print(f"\n💡 备选配置:")
            for device, baudrate in successful_configs[1:]:
                print(f"   - {device} @ {baudrate}")
            print(f"   如果推荐配置有问题，可以尝试这些备选配置")
    else:
        print(f"❌ 所有配置都失败了")
        print(f"可能的问题:")
        print(f"- 飞控未正确连接")
        print(f"- 飞控固件问题")
        print(f"- 需要其他波特率或设备")

if __name__ == "__main__":
    asyncio.run(main())
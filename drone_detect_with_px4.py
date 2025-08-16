import os
import airsim
import cv2
import numpy as np
import torch
import torch.backends.cudnn as cudnn
import time
import asyncio
import math
from pathlib import Path
from threading import Thread
import queue
from mavsdk import System
from mavsdk.offboard import VelocityBodyYawspeed

from models.experimental import attempt_load
from utils.torch_utils import select_device
from utils.datasets import letterbox
from utils.utils import non_max_suppression, scale_coords, check_img_size
from target_tracking import TargetTracker, TargetInfo, PX4NavigationController
from px4_control import PX4Controller

# 全局调试设置
DEBUG = True  # 设置为True开启详细输出
# 使用mavsdk_server连接

class NavigationFrameGrabber:
    def __init__(self, client, cam_name = 'fpv_cam'):
        self.client = client
        self.cam_name = cam_name
        self.q = queue.Queue(maxsize=2)
        self.running = False
        self.t = None

    def start(self):
        if self.running:
            return
        self.running = True
        self.t = Thread(target=self._loop, daemon=True)
        self.t.start()

    def stop(self):
        self.running = False
        if self.t is not None:
            self.t.join(timeout=1.0)

    def get(self, timeout=0.01):
        try:
            return self.q.get(timeout=timeout)
        except queue.Empty:
            return None

    def _loop(self):
        while self.running:
            try:
                resp = self.client.simGetImages([airsim.ImageRequest(self.cam_name, airsim.ImageType.Scene, False, False)])
                if not resp:
                    continue
                r0 = resp[0]
                h, w = r0.height, r0.width
                if h == 0 or w == 0:
                    continue
                buf = r0.image_data_uint8
                if buf is None or len(buf) == 0:
                    continue
                arr = np.frombuffer(buf, dtype=np.uint8)
                expected4 = h * w * 4
                expected3 = h * w * 3
                if arr.size == expected4:
                    img = arr.reshape(h, w, 4)[:, :, :3]
                elif arr.size == expected3:
                    img = arr.reshape(h, w, 3)
                else:
                    png_bytes = self.client.simGetImage(self.cam_name, airsim.ImageType.Scene)
                    if png_bytes is None:
                        continue
                    img_data = np.frombuffer(png_bytes, dtype=np.uint8)
                    img = cv2.imdecode(img_data, cv2.IMREAD_COLOR)
                    if img is None or img.size == 0:
                        continue
                img = img.copy()
                if not self.q.empty():
                    try:
                        self.q.get_nowait()
                    except queue.Empty:
                        pass
                self.q.put_nowait(img)
            except Exception:
                pass

def load_model(weights_path='weights/drone.pt', imgsz=256, device_str=''):
    device = select_device(device_str)
    model = attempt_load(weights_path, map_location=device)
    model.eval()
    half = device.type != 'cpu'
    if half:
        model.half()
    conf_thres = 0.25  # 降低检测阈值，使检测更敏感
    iou_thres = 0.45
    names = getattr(model, 'names', None)
    if names is None:
        try:
            nc = int(model.model[-1].nc)
            names = [str(i) for i in range(nc)]
        except Exception:
            names = []
    return model, device, imgsz, names, half, conf_thres, iou_thres

class PX4CommandSender:
    def __init__(self, mavsdk_server_address="localhost", mavsdk_server_port=50051):
        self.px4 = PX4Controller(mavsdk_server_address=mavsdk_server_address, mavsdk_server_port=mavsdk_server_port)
        self.is_connected = False
        self.is_armed = False
        self.is_offboard = False
        self.last_command_time = 0
        self.command_interval = 0.3  # 增加命令发送间隔(秒)，减轻通信负担
    
    async def setup(self):
        """设置PX4连接"""
        connection_result = await self.px4.connect()
        self.is_connected = connection_result
        if connection_result:
            print("[PX4] 连接已建立")
        else:
            print("[PX4] 连接失败")
    
    async def arm_and_takeoff(self):
        """解锁并起飞"""
        if not self.is_connected:
            print("[PX4] 未连接，无法解锁起飞")
            return False
        
        if not self.is_armed:
            if await self.px4.arm():
                self.is_armed = True
                print("[PX4] 已解锁")
                
                if await self.px4.takeoff():
                    print("[PX4] 起飞成功")
                    return True
        return False
    
    async def start_offboard(self):
        """启动Offboard模式，强制接管控制"""
        if not self.is_connected:
            print("[PX4] 未连接，无法启动Offboard模式")
            return False
            
        # 即使未解锁也尝试解锁（强制接管）
        if not self.is_armed:
            print("[PX4] 尝试解锁并接管控制...")
            try:
                await self.px4.arm()
                self.is_armed = True
                print("[PX4] 已强制解锁")
            except Exception as e:
                print(f"[PX4] 解锁失败: {e}")
                # 即使解锁失败也继续尝试启动Offboard模式
        
        if not self.is_offboard:
            try:
                # 发送一个初始设定点
                await self.px4.drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
                
                # 强制启动Offboard模式
                await self.px4.drone.offboard.start()
                self.is_offboard = True
                print("[PX4] ⚠️ Offboard模式已强制启动！已接管控制权")
                return True
            except Exception as e:
                print(f"[PX4] 启动Offboard模式失败: {e}")
                return False
        return True
    
    async def send_command(self, vx, vy, vz, yaw_rate):
        """发送控制命令"""
        current_time = time.time()
        if current_time - self.last_command_time < self.command_interval:
            return False
        
        # 强制检查当前飞行模式
        current_mode = await self.px4.check_flight_mode()
        if current_mode == "OFFBOARD":
            self.is_offboard = True
        else:
            # 如果未启动Offboard模式，尝试启动
            if not self.is_offboard:
                print("[PX4] 尝试启动Offboard模式...")
                if not await self.start_offboard():
                    print("[PX4] ⚠️ 无法启动Offboard模式，无法发送控制命令")
                    return False
                else:
                    print("[PX4] ✅ Offboard模式启动成功，可以发送控制命令")
        
        # 发送速度控制命令
        result = await self.px4.send_velocity_command(vx, vy, vz, yaw_rate)
        if result:
            self.last_command_time = current_time
        return result
    
    async def land(self):
        """降落"""
        return await self.px4.land()
    
    async def return_to_launch(self):
        """返航"""
        return await self.px4.return_to_launch()

async def main():
    print("🚀 启动无人机检测与PX4控制系统")
    
    # 初始化PX4控制器 - 使用本地MAVSDK服务器
    print(f"[系统] 通过本地MAVSDK服务器连接到PX4")
    px4_sender = PX4CommandSender(mavsdk_server_address="localhost", mavsdk_server_port=50051)
    await px4_sender.setup()
    
    # 初始化AirSim客户端
    client = airsim.MultirotorClient()
    client.confirmConnection()
    print("✅ AirSim连接成功")
    
    # 设置相机角度 - 向下倾斜30度以便更好地看到目标
    client.simSetCameraPose("fpv_cam", airsim.Pose(
        airsim.Vector3r(0.4, 0, 0),  # 位置：前方0.4米
        airsim.to_quaternion(math.radians(-30), 0, 0)  # 俯仰角-30度(向下)
    ))
    print("[相机] 已设置相机俯仰角为-30度(向下)")
    
    # 获取图像尺寸
    test_img = client.simGetImages([airsim.ImageRequest('fpv_cam', airsim.ImageType.Scene, False, False)])
    if test_img and len(test_img) > 0:
        img_width = test_img[0].width
        img_height = test_img[0].height
        print(f"📷 图像尺寸: {img_width}x{img_height}")
    else:
        img_width, img_height = 640, 360
        print(f"⚠️  使用默认图像尺寸: {img_width}x{img_height}")
    
    # 初始化目标跟踪和导航控制器
    tracker = TargetTracker(image_width=img_width, image_height=img_height, camera_fov_deg=90.0)
    nav_controller = PX4NavigationController(tracker)
    
    cudnn.benchmark = True
    cv2.setNumThreads(0)

    # 加载YOLOv5模型
    print("📦 正在加载YOLOv5模型...")
    model, device, imgsz, names, half, conf_thres, iou_thres = load_model()
    stride = int(model.stride.max()) if hasattr(model, 'stride') else 32
    imgsz = check_img_size(imgsz, s=stride)
    
    # 预热模型
    if device.type != 'cpu':
        dummy = torch.zeros((1, 3, imgsz, imgsz), device=device)
        _ = model(dummy.half() if half else dummy)
    print("✅ 模型加载完成")
    
    grabber = NavigationFrameGrabber(client, 'fpv_cam')
    grabber.start()

    # 创建视频窗口
    cv2.namedWindow("无人机检测与PX4控制", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("无人机检测与PX4控制", img_width, img_height)

    # 性能监控变量
    frame_count = 0
    start_time = time.time()
    fps = 0
    frame_index = 0
    last_dets = None
    
    # 导航控制变量
    navigation_active = False  # 默认关闭导航模式，由QGC控制
    px4_control_active = False  # PX4控制默认关闭
    target_detected = False  # 是否检测到目标
    last_control_time = time.time()
    control_interval = 0.1  # 控制命令发送间隔(秒)
    auto_attack_mode = True  # 自动攻击模式（检测到目标后自动接管控制）

    try:
        # 检查连接状态
        if px4_sender.is_connected:
            print("[系统] PX4连接成功，等待目标检测...")
            print("[系统] 飞机由QGC控制，检测到目标后将自动接管")
        else:
            print("[系统] 未连接到PX4，仅运行检测功能")
            auto_attack_mode = False  # 如果未连接PX4，禁用自动攻击模式
        
        while True:
            # 从采集线程获取最新图像
            frame = grabber.get()
            if frame is None:
                await asyncio.sleep(0.01)
                continue

            if frame is None or frame.size == 0:
                print("获取图像失败，重试中...")
                await asyncio.sleep(0.01)
                continue

            frame_index += 1
            im0 = frame
            do_infer = (frame_index % 3 == 0)  # 每3帧推理一次，减轻系统负担
            rendered_frame = im0.copy()

            target_info = None  # 存储目标信息用于导航控制
            
            if do_infer:
                # 预处理
                img = letterbox(im0, new_shape=imgsz)[0]
                img = img[:, :, ::-1].transpose(2, 0, 1)
                img = np.ascontiguousarray(img)
                img_tensor = torch.from_numpy(img).to(device, non_blocking=True)
                img_tensor = img_tensor.half() if half else img_tensor.float()
                img_tensor /= 255.0
                if img_tensor.ndimension() == 3:
                    img_tensor = img_tensor.unsqueeze(0)

                # 推理
                with torch.no_grad():
                    pred = model(img_tensor, augment=False)[0]
                dets = non_max_suppression(pred, conf_thres, iou_thres)[0]

                # 后处理
                last_dets = None
                if dets is not None and len(dets):
                    dets[:, :4] = scale_coords(img_tensor.shape[2:], dets[:, :4], rendered_frame.shape).round()
                    last_dets = dets.to('cpu').numpy()
                    print(f"[推理] 检测到 {len(last_dets)} 个目标", flush=True)
                    for i, d in enumerate(last_dets):
                        print(f"  目标 {i+1}: 置信度={float(d[4]):.2f}, 类别={int(d[5])}", flush=True)
                    
                    # 检测到目标，如果启用了自动攻击模式，则激活控制
                    if auto_attack_mode and not navigation_active:
                        print("[系统] 检测到目标！激活自动攻击模式")
                        navigation_active = True
                        
                        # 启动Offboard模式接管控制 - 使用await确保完成
                        if not px4_sender.is_offboard:
                            print("[系统] 尝试启动Offboard模式接管控制...")
                            offboard_success = await px4_sender.start_offboard()
                            if offboard_success:
                                px4_control_active = True
                                print("[系统] ⚠️ 已接管飞机控制！开始执行攻击")
                                # 立即发送一个前进命令，确保控制生效
                                await px4_sender.send_command(1.0, 0.0, 0.0, 0.0)
                            else:
                                print("[系统] ⚠️ 无法接管控制！请检查飞机状态")
                                navigation_active = False
                        
                else:
                    print("[推理] 未检测到目标", flush=True)
                    
                    # 如果之前检测到目标但现在丢失，且在自动攻击模式下，继续保持当前姿态前进
                    if navigation_active and auto_attack_mode:
                        # 继续保持当前姿态前进，包括俯仰角和横滚角
                        if px4_control_active:
                            # 获取上一次的控制命令，保持所有控制参数不变
                            # 注意：这里我们不设置vz=0，而是保持上一次的垂直速度控制
                            # 这样可以保持当前的俯仰角和横滚角
                            
                            # 创建一个静态变量来存储最后一次的控制命令
                            if not hasattr(main, "last_control_commands"):
                                main.last_control_commands = {
                                    "vx": 1.0,  # 保持1m/s前进速度
                                    "vy": 0.0,
                                    "vz": 0.0,
                                    "yaw_rate": 0.0
                                }
                            
                            # 使用最后一次的控制命令，但确保前进速度为1m/s
                            await px4_sender.send_command(
                                1.0,  # 固定为1m/s前进速度
                                main.last_control_commands["vy"],  # 保持横滚角
                                main.last_control_commands["vz"],  # 保持俯仰角
                                main.last_control_commands["yaw_rate"]  # 保持偏航角速度
                            )
                            print(f"[系统] 目标丢失，保持当前姿态继续前进 - 俯仰:{main.last_control_commands['vz']:.2f}, 横滚:{main.last_control_commands['vy']:.2f}")

            # 绘制检测结果和导航信息
            if last_dets is not None and len(last_dets):
                # 找到置信度最高的目标作为主要跟踪目标
                best_idx = np.argmax([float(d[4]) for d in last_dets])
                
                for i, det in enumerate(last_dets):
                    x1, y1, x2, y2 = map(int, det[:4].tolist() if hasattr(det, 'tolist') else det[:4])
                    conf = float(det[4])
                    cls = int(det[5])
                    label_name = names[cls] if isinstance(names, (list, tuple)) and cls < len(names) else str(cls)
                    
                    # 计算目标中心点
                    center_x = (x1 + x2) // 2
                    center_y = (y1 + y2) // 2
                    width = x2 - x1
                    height = y2 - y1
                    
                    # 如果是置信度最高的目标，保存其信息用于导航
                    if i == best_idx:
                        target_info = TargetInfo(
                            center_x=center_x,
                            center_y=center_y,
                            width=width,
                            height=height,
                            confidence=conf,
                            class_name=label_name,
                            bbox=(x1, y1, x2, y2),
                            timestamp=time.time()
                        )
                        
                        # 添加到跟踪历史
                        tracker.add_target_to_history(target_info)
                        
                        # 主要目标用红色框
                        cv2.rectangle(rendered_frame, (x1, y1), (x2, y2), (0, 0, 255), 3)
                        # 绘制中心点
                        cv2.circle(rendered_frame, (center_x, center_y), 5, (0, 0, 255), -1)
                        # 绘制十字准星
                        cv2.line(rendered_frame, (center_x-20, center_y), (center_x+20, center_y), (0, 0, 255), 2)
                        cv2.line(rendered_frame, (center_x, center_y-20), (center_x, center_y+20), (0, 0, 255), 2)
                        
                        # 计算脱靶量
                        offset = tracker.calculate_offset(target_info)
                        
                        # 显示脱靶量信息
                        offset_text = f"偏移: ({offset.pixel_offset_x:+.0f}, {offset.pixel_offset_y:+.0f})"
                        normalized_text = f"归一化: ({offset.normalized_x:+.3f}, {offset.normalized_y:+.3f})"
                        distance_text = f"距离: {offset.distance_pixels:.0f}px"
                        
                        cv2.putText(rendered_frame, offset_text, (x1, max(y1 - 45, 0)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
                        cv2.putText(rendered_frame, normalized_text, (x1, max(y1 - 25, 0)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
                        cv2.putText(rendered_frame, distance_text, (x1, max(y1 - 5, 0)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
                        
                        # 导航控制
                        current_time = time.time()
                        if navigation_active and (current_time - last_control_time) > control_interval:
                            # 计算控制命令
                            commands = nav_controller.calculate_control_commands(offset)
                            
                            # 输出控制信息（强制刷新缓冲区）
                            print(f"[导航] 目标: {label_name} | "
                                  f"偏移: ({offset.pixel_offset_x:+.0f}, {offset.pixel_offset_y:+.0f}) | "
                                  f"控制: vx={commands['velocity_x']:.2f}, vy={commands['velocity_y']:.2f}, "
                                  f"yaw_rate={commands['yaw_rate']:.2f}", flush=True)
                            
                            # 发送控制命令到PX4
                            if px4_control_active:
                                # 固定翼飞机需要更高的速度限制
                                vx = max(min(commands['velocity_x'], 30.0), -30.0)  # 增加到30m/s
                                vy = max(min(commands['velocity_y'], 15.0), -15.0)  # 增加到15m/s
                                yaw_rate = max(min(commands['yaw_rate'], 45.0), -45.0)  # 增加到45度/秒
                                
                                # 检查是否有垂直速度参数
                                vz = commands.get('velocity_z', 0.0)
                                
                                # 固定翼飞机需要更大的垂直速度范围
                                vz = max(min(vz, 10.0), -8.0)  # 增加垂直速度限制到+10.0/-8.0 m/s
                                
                                # 发送命令
                                if await px4_sender.send_command(vx, vy, vz, yaw_rate):
                                    print(f"[PX4] 已发送控制命令: vx={vx:.2f}, vy={vy:.2f}, vz={vz:.2f}, yaw_rate={yaw_rate:.2f}")
                                    print(f"[高度控制] 目标位置: {'上方' if offset.normalized_y < 0 else '下方'}, 垂直速度: {vz:.2f} m/s")
                                    
                                    # 保存最后一次的控制命令，用于目标丢失时保持姿态
                                    if not hasattr(main, "last_control_commands"):
                                        main.last_control_commands = {}
                                    main.last_control_commands = {
                                        "vx": vx,
                                        "vy": vy,
                                        "vz": vz,
                                        "yaw_rate": yaw_rate
                                    }
                            
                            last_control_time = current_time
                        else:
                            # 即使不在导航模式下也输出目标信息
                            print(f"[检测] 目标: {label_name} | "
                                  f"位置: ({center_x}, {center_y}) | "
                                  f"尺寸: {width}x{height} | "
                                  f"置信度: {conf:.3f}", flush=True)
                    else:
                        # 其他目标用绿色框
                        cv2.rectangle(rendered_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    
                    # 显示标签
                    label = f"{label_name} {conf:.2f}"
                    cv2.putText(rendered_frame, label, (x1, max(y1 - 65, 0)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            # 绘制图像中心十字线
            cv2.line(rendered_frame, (tracker.center_x-30, tracker.center_y), 
                     (tracker.center_x+30, tracker.center_y), (128, 128, 128), 1)
            cv2.line(rendered_frame, (tracker.center_x, tracker.center_y-30), 
                     (tracker.center_x, tracker.center_y+30), (128, 128, 128), 1)

            # 计算并显示FPS
            frame_count += 1
            elapsed_time = time.time() - start_time
            if elapsed_time >= 1.0:
                fps = frame_count / elapsed_time
                frame_count = 0
                start_time = time.time()

            # 显示状态信息
            cv2.putText(rendered_frame, f"FPS: {fps:.1f}", (20, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
            # 显示控制状态
            if navigation_active:
                control_status = "攻击模式: 激活"
                control_color = (0, 0, 255)  # 红色表示攻击模式
            else:
                control_status = "QGC控制: 正常"
                control_color = (0, 255, 0)  # 绿色表示正常
            cv2.putText(rendered_frame, control_status, (20, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, control_color, 2)
            
            auto_status = "自动攻击: 开启" if auto_attack_mode else "自动攻击: 关闭"
            auto_color = (0, 255, 255) if auto_attack_mode else (128, 128, 128)
            cv2.putText(rendered_frame, auto_status, (20, 90),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, auto_color, 2)
            
            target_count = len(last_dets) if last_dets is not None else 0
            cv2.putText(rendered_frame, f"目标数: {target_count}", (20, 120),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

            # 显示检测结果
            cv2.imshow("无人机检测与PX4控制", rendered_frame)

            # 按键控制
            key = cv2.waitKey(1) & 0xFF
            if key == 27:  # ESC键退出
                break
            elif key == ord('a') or key == ord('A'):  # A键切换自动攻击模式
                auto_attack_mode = not auto_attack_mode
                status = "开启" if auto_attack_mode else "关闭"
                print(f"[系统] 自动攻击模式已{status}")
                if not auto_attack_mode and navigation_active:
                    # 如果关闭自动攻击模式且当前在攻击状态，则停止攻击
                    navigation_active = False
                    px4_control_active = False
                    print("[系统] 已停止攻击，控制权交还QGC")
            elif key == ord('e') or key == ord('E'):  # E键紧急停止攻击
                if navigation_active:
                    navigation_active = False
                    px4_control_active = False
                    print("[系统] 🚨 紧急停止攻击！控制权交还QGC")
                    # 发送停止命令
                    if px4_sender.is_connected:
                        await px4_sender.send_command(0.0, 0.0, 0.0, 0.0)
            elif key == ord('s') or key == ord('S'):  # S键保存截图
                timestamp = int(time.time())
                filename = f'px4_screenshot_{timestamp}.jpg'
                cv2.imwrite(filename, rendered_frame)
                print(f"[系统] 截图已保存: {filename}")

            # 短暂等待，让异步任务有机会执行
            await asyncio.sleep(0.001)

    except KeyboardInterrupt:
        print("程序被用户中断")
    finally:
        # 如果在攻击模式，停止攻击并交还控制权
        if navigation_active:
            print("[系统] 停止攻击，交还控制权...")
            if px4_sender.is_connected:
                await px4_sender.send_command(0.0, 0.0, 0.0, 0.0)
                try:
                    # 尝试退出Offboard模式
                    await px4_sender.px4.drone.offboard.stop()
                    print("[系统] 已退出Offboard模式")
                except Exception as e:
                    print(f"[系统] 退出Offboard模式失败: {e}")
        
        try:
            grabber.stop()
        except Exception:
            pass
        cv2.destroyAllWindows()
        print("程序已退出")
        
        # 输出最终统计信息
        print("\n" + "="*50)
        print("🎯 无人机目标攻击系统运行总结:")
        print(f"• 最终FPS: {fps:.1f}")
        print(f"• 攻击模式: {'激活' if navigation_active else '未激活'}")
        print(f"• 自动攻击: {'开启' if auto_attack_mode else '关闭'}")
        print("• 按键说明:")
        print("  - A: 切换自动攻击模式")
        print("  - E: 紧急停止攻击")
        print("  - S: 保存截图")
        print("  - ESC: 退出程序")
        print("\n• 系统说明:")
        print("  - 默认由QGC地面站控制飞行")
        print("  - 检测到目标后自动接管控制并攻击")
        print("  - 攻击模式下拒绝QGC控制命令")

if __name__ == "__main__":
    # 运行主程序
    asyncio.run(main())
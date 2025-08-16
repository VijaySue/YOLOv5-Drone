import numpy as np
import math
import time
from dataclasses import dataclass
from typing import Optional, Tuple, Dict, Any

@dataclass
class TargetInfo:
    """目标信息数据类"""
    center_x: int
    center_y: int
    width: int
    height: int
    confidence: float
    class_name: str
    bbox: Tuple[int, int, int, int]
    timestamp: float

@dataclass
class OffsetResult:
    """脱靶量计算结果"""
    pixel_offset_x: float  # 像素偏移量 (正值表示目标在图像中心右侧)
    pixel_offset_y: float  # 像素偏移量 (正值表示目标在图像中心下方)
    normalized_x: float    # 归一化偏移量 [-1, 1]
    normalized_y: float    # 归一化偏移量 [-1, 1]
    distance_pixels: float # 距离中心的像素距离
    angle_deg: float       # 相对于图像中心的角度 (度)
    target_size_ratio: float # 目标大小占图像的比例

class TargetTracker:
    """目标跟踪和脱靶量计算类"""
    
    def __init__(self, image_width: int = 640, image_height: int = 360, 
                 camera_fov_deg: float = 90.0):
        """
        初始化目标跟踪器
        
        Args:
            image_width: 图像宽度
            image_height: 图像高度
            camera_fov_deg: 相机视场角(度)
        """
        self.image_width = image_width
        self.image_height = image_height
        self.camera_fov_deg = camera_fov_deg
        
        # 图像中心点
        self.center_x = image_width // 2
        self.center_y = image_height // 2
        
        # 计算每像素对应的角度
        self.pixels_per_degree = image_width / camera_fov_deg
        self.degrees_per_pixel = camera_fov_deg / image_width
        
        # 目标历史记录用于滤波
        self.target_history = []
        self.max_history = 5
        
        print(f"目标跟踪器初始化:")
        print(f"  图像尺寸: {image_width}x{image_height}")
        print(f"  图像中心: ({self.center_x}, {self.center_y})")
        print(f"  相机视场角: {camera_fov_deg}°")
        print(f"  角度分辨率: {self.degrees_per_pixel:.4f}°/pixel")
    
    def calculate_offset(self, target: TargetInfo) -> OffsetResult:
        """
        计算目标相对于图像中心的脱靶量
        
        Args:
            target: 目标信息
            
        Returns:
            OffsetResult: 脱靶量计算结果
        """
        # 计算像素偏移量
        pixel_offset_x = target.center_x - self.center_x
        pixel_offset_y = target.center_y - self.center_y
        
        # 归一化偏移量 [-1, 1]
        normalized_x = pixel_offset_x / (self.image_width / 2)
        normalized_y = pixel_offset_y / (self.image_height / 2)
        
        # 限制在[-1, 1]范围内
        normalized_x = max(-1.0, min(1.0, normalized_x))
        normalized_y = max(-1.0, min(1.0, normalized_y))
        
        # 计算距离中心的像素距离
        distance_pixels = math.sqrt(pixel_offset_x**2 + pixel_offset_y**2)
        
        # 计算角度 (以图像中心为原点，右为正X，下为正Y)
        angle_rad = math.atan2(pixel_offset_y, pixel_offset_x)
        angle_deg = math.degrees(angle_rad)
        
        # 计算目标大小占图像的比例
        target_area = target.width * target.height
        image_area = self.image_width * self.image_height
        target_size_ratio = target_area / image_area
        
        return OffsetResult(
            pixel_offset_x=pixel_offset_x,
            pixel_offset_y=pixel_offset_y,
            normalized_x=normalized_x,
            normalized_y=normalized_y,
            distance_pixels=distance_pixels,
            angle_deg=angle_deg,
            target_size_ratio=target_size_ratio
        )
    
    def calculate_angular_offset(self, target: TargetInfo) -> Tuple[float, float]:
        """
        计算目标相对于图像中心的角度偏移量
        
        Args:
            target: 目标信息
            
        Returns:
            Tuple[float, float]: (水平角度偏移, 垂直角度偏移) 单位：度
        """
        pixel_offset_x = target.center_x - self.center_x
        pixel_offset_y = target.center_y - self.center_y
        
        # 转换为角度偏移
        angular_offset_x = pixel_offset_x * self.degrees_per_pixel
        angular_offset_y = pixel_offset_y * self.degrees_per_pixel
        
        return angular_offset_x, angular_offset_y
    
    def add_target_to_history(self, target: TargetInfo):
        """添加目标到历史记录"""
        self.target_history.append(target)
        if len(self.target_history) > self.max_history:
            self.target_history.pop(0)
    
    def get_filtered_target(self) -> Optional[TargetInfo]:
        """获取滤波后的目标位置"""
        if not self.target_history:
            return None
        
        if len(self.target_history) == 1:
            return self.target_history[0]
        
        # 简单的移动平均滤波
        avg_x = sum(t.center_x for t in self.target_history) / len(self.target_history)
        avg_y = sum(t.center_y for t in self.target_history) / len(self.target_history)
        avg_width = sum(t.width for t in self.target_history) / len(self.target_history)
        avg_height = sum(t.height for t in self.target_history) / len(self.target_history)
        
        # 使用最新的其他信息
        latest = self.target_history[-1]
        
        return TargetInfo(
            center_x=int(avg_x),
            center_y=int(avg_y),
            width=int(avg_width),
            height=int(avg_height),
            confidence=latest.confidence,
            class_name=latest.class_name,
            bbox=latest.bbox,
            timestamp=latest.timestamp
        )

class PX4NavigationController:
    """PX4飞控导航控制器"""
    
    def __init__(self, tracker: TargetTracker):
        """
        初始化PX4导航控制器
        
        Args:
            tracker: 目标跟踪器
        """
        self.tracker = tracker
        
        # PID控制参数
        self.pid_x = PIDController(kp=0.5, ki=0.1, kd=0.2)
        self.pid_y = PIDController(kp=0.5, ki=0.1, kd=0.2)
        
        # 控制限制
        self.max_velocity = 2.0  # m/s
        self.max_angular_velocity = 30.0  # deg/s
        
        # 死区设置
        self.deadzone_pixels = 20  # 像素死区
        self.deadzone_normalized = 0.05  # 归一化死区
        
        print(f"PX4导航控制器初始化:")
        print(f"  最大速度: {self.max_velocity} m/s")
        print(f"  最大角速度: {self.max_angular_velocity} deg/s")
        print(f"  死区: {self.deadzone_pixels} pixels")
    
    def calculate_control_commands(self, offset: OffsetResult) -> Dict[str, float]:
        """
        根据脱靶量计算PX4控制命令
        
        Args:
            offset: 脱靶量计算结果
            
        Returns:
            Dict: 包含控制命令的字典
        """
        # 相机俯仰角为-30度，需要考虑这个角度对控制的影响
        camera_pitch_deg = -30.0  # 相机向下倾斜30度
        
        # 检查是否在死区内
        if abs(offset.distance_pixels) < self.deadzone_pixels:
            return {
                'velocity_x': 1.0,  # 即使目标居中也保持前进速度
                'velocity_y': 0.0,
                'velocity_z': 0.0,  # 不需要上下移动
                'yaw_rate': 0.0,
                'status': 'target_centered'
            }
        
        # 设置基础前进速度
        base_velocity_x = 1.0  # 基础前进速度 (m/s)
        
        # 根据目标大小调整前进速度 - 目标越大（越近）速度越快
        # 目标占比越大，加速因子越大
        target_size_factor = 1.0 + min(offset.target_size_ratio * 15, 2.0)  # 限制加速因子
        velocity_x = base_velocity_x * target_size_factor
        
        # 确保最小前进速度
        velocity_x = max(0.8, velocity_x)
        
        # 计算左右移动速度 - 直接使用归一化偏移量
        # 目标在右侧(+x)时，需要向右移动(+y)
        velocity_y = offset.normalized_x * 1.5  # 增加响应速度
        
        # 计算上下移动速度 - 考虑相机俯仰角的影响
        # 当相机向下倾斜时，图像中的y轴偏移同时影响前进速度和上下移动
        # 目标在图像下方(+y)时，可能需要向下移动(+z)或减小前进速度
        
        # 根据相机俯仰角计算垂直分量
        # 当目标在图像下方，且相机向下倾斜时，需要适当减小前进速度
        if offset.normalized_y > 0:  # 目标在图像下方
            # 减小前进速度，因为目标可能在无人机下方
            velocity_x_correction = -offset.normalized_y * 0.5
            velocity_x = max(0.5, velocity_x + velocity_x_correction)
            
            # 向下移动以接近目标
            velocity_z = offset.normalized_y * 0.5  # 正值表示向下移动
        else:  # 目标在图像上方
            # 可能需要向上移动或增加前进速度
            velocity_z = offset.normalized_y * 0.5  # 负值表示向上移动
        
        # 计算偏航角速度 - 用于快速对准目标
        # 目标在右侧时，需要向右偏航(正值)
        yaw_rate = offset.normalized_x * self.max_angular_velocity * 0.8
        
        # 限制速度
        velocity_x = max(-self.max_velocity, min(self.max_velocity, velocity_x))
        velocity_y = max(-self.max_velocity, min(self.max_velocity, velocity_y))
        velocity_z = max(-0.5, min(0.5, velocity_z))  # 限制垂直速度
        yaw_rate = max(-self.max_angular_velocity, min(self.max_angular_velocity, yaw_rate))
        
        return {
            'velocity_x': velocity_x,
            'velocity_y': velocity_y,
            'velocity_z': velocity_z,
            'yaw_rate': yaw_rate,
            'status': 'tracking'
        }
    
    def generate_mavlink_commands(self, commands: Dict[str, float]) -> str:
        """
        生成MAVLink格式的控制命令
        
        Args:
            commands: 控制命令字典
            
        Returns:
            str: MAVLink命令字符串
        """
        if commands['status'] == 'target_centered':
            return "# Target centered - holding position"
        
        # 生成SET_POSITION_TARGET_LOCAL_NED命令
        mavlink_cmd = f"""
# MAVLink Control Commands (timestamp: {time.time():.3f})
SET_POSITION_TARGET_LOCAL_NED:
  velocity_x: {commands['velocity_x']:.3f}  # m/s (forward/backward)
  velocity_y: {commands['velocity_y']:.3f}  # m/s (left/right)
  yaw_rate: {commands['yaw_rate']:.3f}      # deg/s (rotation)
  coordinate_frame: MAV_FRAME_BODY_OFFSET_NED
  type_mask: 0b0000111111000111  # Use velocity control
"""
        return mavlink_cmd

class PIDController:
    """简单的PID控制器"""
    
    def __init__(self, kp: float, ki: float, kd: float):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        
        self.prev_error = 0.0
        self.integral = 0.0
        self.prev_time = time.time()
    
    def update(self, error: float) -> float:
        """更新PID控制器"""
        current_time = time.time()
        dt = current_time - self.prev_time
        
        if dt <= 0.0:
            dt = 0.01  # 防止除零
        
        # 比例项
        proportional = self.kp * error
        
        # 积分项
        self.integral += error * dt
        integral_term = self.ki * self.integral
        
        # 微分项
        derivative = (error - self.prev_error) / dt
        derivative_term = self.kd * derivative
        
        # 更新历史值
        self.prev_error = error
        self.prev_time = current_time
        
        return proportional + integral_term + derivative_term
    
    def reset(self):
        """重置PID控制器"""
        self.prev_error = 0.0
        self.integral = 0.0
        self.prev_time = time.time()

def main():
    """测试脱靶量计算功能"""
    print("=== 目标跟踪和脱靶量计算测试 ===")
    
    # 初始化跟踪器
    tracker = TargetTracker(image_width=640, image_height=360, camera_fov_deg=90.0)
    controller = PX4NavigationController(tracker)
    
    # 模拟目标数据
    test_targets = [
        TargetInfo(320, 180, 50, 30, 0.85, "drone", (295, 165, 345, 195), time.time()),  # 中心
        TargetInfo(400, 180, 50, 30, 0.90, "drone", (375, 165, 425, 195), time.time()),  # 右侧
        TargetInfo(240, 180, 50, 30, 0.80, "drone", (215, 165, 265, 195), time.time()),  # 左侧
        TargetInfo(320, 120, 50, 30, 0.75, "drone", (295, 105, 345, 135), time.time()),  # 上方
        TargetInfo(320, 240, 50, 30, 0.88, "drone", (295, 225, 345, 255), time.time()),  # 下方
    ]
    
    print("\n目标位置测试:")
    for i, target in enumerate(test_targets):
        print(f"\n--- 测试目标 {i+1} ---")
        print(f"目标位置: ({target.center_x}, {target.center_y})")
        
        # 计算脱靶量
        offset = tracker.calculate_offset(target)
        print(f"像素偏移: ({offset.pixel_offset_x:.1f}, {offset.pixel_offset_y:.1f})")
        print(f"归一化偏移: ({offset.normalized_x:.3f}, {offset.normalized_y:.3f})")
        print(f"距离中心: {offset.distance_pixels:.1f} pixels")
        print(f"角度: {offset.angle_deg:.1f}°")
        print(f"目标大小比例: {offset.target_size_ratio:.4f}")
        
        # 计算角度偏移
        angular_x, angular_y = tracker.calculate_angular_offset(target)
        print(f"角度偏移: ({angular_x:.2f}°, {angular_y:.2f}°)")
        
        # 计算控制命令
        commands = controller.calculate_control_commands(offset)
        print(f"控制命令: {commands}")
        
        # 生成MAVLink命令
        mavlink = controller.generate_mavlink_commands(commands)
        print(f"MAVLink命令:\n{mavlink}")

if __name__ == "__main__":
    main()
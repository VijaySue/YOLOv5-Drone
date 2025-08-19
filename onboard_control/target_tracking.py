"""
目标跟踪模块 - 负责计算目标位置和控制命令

此模块提供目标跟踪功能，包括计算目标相对于图像中心的偏移量，
以及根据目标位置计算控制命令。
"""

import math

class TargetTracker:
    """目标跟踪和脱靶量计算类"""

    def __init__(self, image_width: int = 640, image_height: int = 360,
                 fov_degrees: float = 90.0):
        """
        初始化目标跟踪器

        Args:
            image_width: 图像宽度
            image_height: 图像高度
            fov_degrees: 相机视场角(度)
        """
        self.image_width = image_width
        self.image_height = image_height
        self.camera_fov_degrees = fov_degrees

        # 图像中心点
        self.center_x = image_width // 2
        self.center_y = image_height // 2

        # 计算每像素对应的角度
        self.pixels_per_degree = image_width / fov_degrees
        self.degrees_per_pixel = fov_degrees / image_width

    def calculate_control_command(self, target_x, target_y, target_width, target_height):
        """
        计算控制命令
        
        根据目标位置和大小计算控制命令，包括前向速度、横向速度、
        垂直速度和偏航角速度。
        
        Args:
            target_x: 目标中心X坐标
            target_y: 目标中心Y坐标
            target_width: 目标宽度
            target_height: 目标高度
            
        Returns:
            Tuple[float, float, float, float]: (vx, vy, vz, yaw_rate)
        """
        # 计算目标相对于图像中心的偏移
        offset_x = target_x - self.center_x
        offset_y = target_y - self.center_y
        
        # 归一化偏移量 [-1, 1]
        normalized_x = offset_x / (self.image_width / 2)
        normalized_y = offset_y / (self.image_height / 2)
        
        # 限制在[-1, 1]范围内
        normalized_x = max(-1.0, min(1.0, normalized_x))
        normalized_y = max(-1.0, min(1.0, normalized_y))
        
        # 计算控制命令
        # 这里使用简单的比例控制，可以根据需要调整增益
        yaw_rate = -normalized_x * 30.0  # 最大30度/秒
        vz = normalized_y * 2.0  # 最大2米/秒
        
        # 前进速度固定
        vx = 5.0  # 5米/秒
        
        # 横向速度为0
        vy = 0.0
        
        return vx, vy, vz, yaw_rate
"""目标跟踪模块 - 负责计算目标位置和控制命令"""

import math

class TargetTracker:
    """目标跟踪和脱靶量计算类"""

    def __init__(self, image_width: int = 640, image_height: int = 360, 
                 max_roll_rate: float = 45.0, max_pitch_rate: float = 25.0, max_yaw_rate: float = 10.0,
                 roll_rate_gain: float = 2.0, pitch_rate_gain: float = 1.5, yaw_rate_gain: float = 1.0, thrust: float = 0.7,
                 camera_fov_horizontal: float = 60.0, camera_fov_vertical: float = 45.0,
                 camera_tilt_angle: float = 0.0):
        """初始化目标跟踪器"""
        self.image_width = image_width
        self.image_height = image_height

        # 图像中心点
        self.center_x = image_width / 2
        self.center_y = image_height / 2
        
        # 角速度控制参数
        self.max_roll_rate = max_roll_rate
        self.max_pitch_rate = max_pitch_rate
        self.max_yaw_rate = max_yaw_rate
        self.roll_rate_gain = roll_rate_gain
        self.pitch_rate_gain = pitch_rate_gain
        self.yaw_rate_gain = yaw_rate_gain
        self.thrust = thrust
        
        # 相机参数
        self.camera_fov_horizontal = camera_fov_horizontal
        self.camera_fov_vertical = camera_fov_vertical
        self.camera_tilt_angle = camera_tilt_angle  # 相机俯仰安装角度，向下为正

    def calculate_control_command(self, target_x, target_y):
        """计算固定翼飞机角速度控制命令"""
        # 计算目标偏离中心的像素距离
        error_x = target_x - self.center_x  # 水平偏差，像素单位，右为正
        error_y = target_y - self.center_y  # 垂直偏差，像素单位，下为正
        
        # 将像素偏差转换为相机坐标系下的角度偏差
        angle_error_x = (error_x / (self.image_width / 2)) * (self.camera_fov_horizontal / 2)
        angle_error_y = (error_y / (self.image_height / 2)) * (self.camera_fov_vertical / 2)
        
        # 考虑相机安装角度进行坐标系转换
        if abs(self.camera_tilt_angle) > 0.1:  # 存在明显的俯仰安装角度
            # 相机倾斜安装时的坐标变换
            cos_tilt = math.cos(math.radians(self.camera_tilt_angle))
            
            # 坐标变换后的角度偏差
            transformed_pitch_error = angle_error_y * cos_tilt
            # 水平偏差不受俯仰安装角度影响
            transformed_roll_error = angle_error_x
        else:
            # 相机水平安装时直接使用原始角度偏差
            transformed_pitch_error = angle_error_y
            transformed_roll_error = angle_error_x
        
        # 比例控制计算
        
        # 横滚角速度控制
        # 目标在右边时向右横滚
        roll_rate = transformed_roll_error * self.roll_rate_gain
        
        # 俯仰角速度控制
        # 目标在图像下方时向下俯仰使目标回到中心
        pitch_rate = transformed_pitch_error * self.pitch_rate_gain
        
        # 偏航角速度控制
        yaw_rate = 0.0  # 固定翼主要靠横滚转弯，偏航保持为零
        
        # 限制最大角速度
        roll_rate = max(-self.max_roll_rate, min(self.max_roll_rate, roll_rate))
        pitch_rate = max(-self.max_pitch_rate, min(self.max_pitch_rate, pitch_rate))
        yaw_rate = max(-self.max_yaw_rate, min(self.max_yaw_rate, yaw_rate))
        
        # 返回角速度控制参数，单位度每秒
        return roll_rate, pitch_rate, yaw_rate, self.thrust

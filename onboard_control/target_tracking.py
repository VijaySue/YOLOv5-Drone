"""目标跟踪模块 - 负责计算目标位置和控制命令"""

class TargetTracker:
    """目标跟踪和脱靶量计算类"""

    def __init__(self, image_width: int = 640, image_height: int = 360, fov_degrees: float = 90.0):
        """初始化目标跟踪器"""
        self.image_width = image_width
        self.image_height = image_height
        self.camera_fov_degrees = fov_degrees

        # 图像中心点和角度换算
        self.center_x = image_width / 2
        self.center_y = image_height / 2
        self.degrees_per_pixel = fov_degrees / image_width

    def calculate_control_command(self, target_x, target_y, target_width, target_height):
        """计算固定翼飞机控制命令"""
        # 计算归一化偏移量 [-1, 1]
        normalized_x = max(-1.0, min(1.0, (target_x - self.center_x) / self.center_x))
        normalized_y = max(-1.0, min(1.0, (target_y - self.center_y) / self.center_y))
        
        # 固定翼飞机控制逻辑
        # 1. 横滚角控制：目标在左右时调整横滚角进行转弯（固定翼主要转弯方式）
        roll_angle = -normalized_x * 25.0  # 最大25度横滚角，负号因为左转需要左横滚
        
        # 2. 俯仰控制：目标在上下时调整俯仰角控制爬升/下降
        pitch_rate = -normalized_y * 15.0  # 最大15度/秒俯仰率，负号因为图像坐标系
        
        # 3. 偏航率：配合横滚角进行协调转弯
        yaw_rate = -normalized_x * 10.0  # 较小的偏航率，配合横滚角
        
        # 4. 前进速度：固定翼需要保持前进速度以维持升力
        vx = 15.0  # 固定翼巡航速度 15m/s
        
        # 5. 横向和垂直速度：固定翼不使用这些控制方式
        vy = 0.0  # 固定翼无法横向平移
        vz = 0.0  # 不直接控制垂直速度，通过俯仰角控制
        
        # 返回控制指令：vx, vy, vz, yaw_rate, pitch_rate, roll_angle
        return vx, vy, vz, yaw_rate, pitch_rate, roll_angle

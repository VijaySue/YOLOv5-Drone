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
        """计算控制命令"""
        # 计算归一化偏移量 [-1, 1]
        normalized_x = max(-1.0, min(1.0, (target_x - self.center_x) / self.center_x))
        normalized_y = max(-1.0, min(1.0, (target_y - self.center_y) / self.center_y))
        
        # 计算控制命令（简单的比例控制）
        yaw_rate = -normalized_x * 30.0  # 最大30度/秒
        vz = normalized_y * 15.0  # 最大15米/秒 (固定翼高速爬升/俯冲)
        vx = 15.0  # 前进速度提高到15米/秒 (固定翼巡航速度)
        vy = 0.0  # 横向速度为0
        
        return vx, vy, vz, yaw_rate

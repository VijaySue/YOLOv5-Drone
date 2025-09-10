"""目标跟踪模块 - 负责计算目标位置和控制命令"""

class TargetTracker:
    """目标跟踪和脱靶量计算类"""

    def __init__(self, image_width: int = 640, image_height: int = 360, 
                 max_roll_angle: float = 25.0, max_pitch_rate: float = 15.0, max_yaw_rate: float = 10.0,
                 roll_rate_gain: float = 2.0, pitch_rate_gain: float = 1.5, yaw_rate_gain: float = 1.0, thrust: float = 0.7):
        """初始化目标跟踪器"""
        self.image_width = image_width
        self.image_height = image_height

        # 图像中心点
        self.center_x = image_width / 2
        self.center_y = image_height / 2
        
        # 控制参数
        self.max_roll_angle = max_roll_angle
        self.max_pitch_rate = max_pitch_rate
        self.max_yaw_rate = max_yaw_rate
        self.roll_rate_gain = roll_rate_gain
        self.pitch_rate_gain = pitch_rate_gain
        self.yaw_rate_gain = yaw_rate_gain
        self.thrust = thrust

    def calculate_control_command(self, target_x, target_y):
        """计算固定翼飞机姿态角控制命令"""
        # 计算归一化偏移量 [-1, 1]
        normalized_x = max(-1.0, min(1.0, (target_x - self.center_x) / self.center_x))
        normalized_y = max(-1.0, min(1.0, (target_y - self.center_y) / self.center_y))
        
        # V尾+副翼固定翼飞机姿态角控制逻辑
        # 1. 横滚角：副翼主要用于横滚稳定，小幅辅助转向
        roll_angle = -normalized_x * self.max_roll_angle * self.roll_rate_gain * 0.3  # 降低副翼作用，仅辅助
        
        # 2. 俯仰角：目标在上下时通过V尾控制俯仰  
        pitch_angle = -normalized_y * self.max_pitch_rate * self.pitch_rate_gain  # 负号因为图像坐标系
        
        # 3. 偏航角：V尾主要转向方式，目标左右偏移时控制偏航
        yaw_angle = -normalized_x * self.max_yaw_rate * self.yaw_rate_gain  # V尾差动控制偏航转向
        
        # 返回姿态角参数：roll_angle, pitch_angle, yaw_angle, thrust
        return roll_angle, pitch_angle, yaw_angle, self.thrust

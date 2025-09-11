"""检测处理模块 - 负责处理目标检测消息"""

import time
import logging
from typing import Optional, Dict, Callable
from ai_msgs.msg import PerceptionTargets
from target_selector import TargetSelector

class DetectionHandler:
    """检测处理器类"""
    
    def __init__(self, config: Dict, target_callback: Optional[Callable] = None):
        """初始化检测处理器
        
        Args:
            config: 配置字典
            target_callback: 目标选中时的回调函数
        """
        self.config = config
        self.target_callback = target_callback
        self.logger = logging.getLogger(__name__)
        
        # 初始化目标选择器
        self.target_selector = TargetSelector(
            image_width=config['image_width'],
            image_height=config['image_height'],
            target_classes=config['target_classes']
        )
        
        # 检测统计
        self.last_detection_time = 0
        
        # 目标选择策略
        self.target_selection = config.get('target_selection', 'nearest')
    
    def process_detection_message(self, msg: PerceptionTargets):
        """处理检测消息
        
        Args:
            msg: 检测消息
        """
        self.last_detection_time = time.time()
        
        if not msg.targets:
            # 减少日志输出频率，避免事件积压
            if self.target_callback:
                self.target_callback(None)
            return
        
        # 过滤有效目标
        valid_targets = self.target_selector.filter_valid_targets(msg.targets)
        
        if valid_targets:
            # 减少日志频率，避免事件积压
            self.logger.debug(f"检测到 {len(valid_targets)} 个有效目标")
            
            # 选择目标
            selected_target = self.target_selector.select_target(valid_targets, self.target_selection)
            
            if selected_target:
                self.logger.debug(f"选中目标: x={selected_target['x']}, y={selected_target['y']}, 类型={selected_target['class_id']}")
                
                # 调用回调函数
                if self.target_callback:
                    self.target_callback(selected_target)
            else:
                if self.target_callback:
                    self.target_callback(None)
        else:
            self.logger.debug("未检测到有效目标")
            if self.target_callback:
                self.target_callback(None)
    
    def is_target_lost(self) -> bool:
        """检查目标是否丢失
        
        Returns:
            如果目标丢失返回True
        """
        if self.last_detection_time == 0:
            return False
        
        current_time = time.time()
        time_since_last = current_time - self.last_detection_time
        return time_since_last > self.config['target_lost_timeout']
    
    def get_detection_stats(self) -> Dict:
        """获取检测统计信息
        
        Returns:
            包含检测统计的字典
        """
        current_time = time.time()
        time_since_last = current_time - self.last_detection_time if self.last_detection_time > 0 else 0
        
        return {
            'time_since_last_detection': time_since_last,
            'target_lost': self.is_target_lost()
        }
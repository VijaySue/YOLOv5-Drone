"""目标选择模块 - 负责从检测结果中选择最佳目标"""

from typing import List, Dict, Optional

class TargetSelector:
    """目标选择器类"""
    
    def __init__(self, image_width: int, image_height: int, target_classes: List[str]):
        """初始化目标选择器
        
        Args:
            image_width: 图像宽度
            image_height: 图像高度  
            target_classes: 目标类别列表
        """
        self.target_classes = target_classes
        self.center_x = image_width // 2
        self.center_y = image_height // 2
    
    def filter_valid_targets(self, targets) -> List[Dict]:
        """过滤有效目标
        
        Args:
            targets: 检测到的目标列表
            
        Returns:
            有效目标列表
        """
        valid_targets = []
        
        for target in targets:
            if hasattr(target, 'rois') and target.rois:
                bbox = target.rois[0].rect
                confidence = getattr(target, 'score', 1.0)
                
                # 检查类别ID是否在目标列表中
                if target.type in self.target_classes:
                    valid_targets.append({
                        'x': bbox.x_offset + bbox.width // 2,
                        'y': bbox.y_offset + bbox.height // 2,
                        'width': bbox.width,
                        'height': bbox.height,
                        'confidence': confidence,
                        'class_id': target.type
                    })
        
        return valid_targets
    
    def select_target(self, valid_targets: List[Dict], strategy: str = 'nearest') -> Optional[Dict]:
        """选择目标
        
        Args:
            valid_targets: 有效目标列表
            strategy: 选择策略 ('nearest', 'largest', 'confidence')
            
        Returns:
            选中的目标，如果没有则返回None
        """
        if not valid_targets:
            return None
        
        if strategy == 'largest':
            return max(valid_targets, key=lambda t: t['width'] * t['height'])
        elif strategy == 'confidence':
            return max(valid_targets, key=lambda t: t['confidence'])
        else:  # 'nearest' - 默认选择最接近中心的目标
            return min(valid_targets, 
                      key=lambda t: ((t['x'] - self.center_x)**2 + (t['y'] - self.center_y)**2)**0.5)
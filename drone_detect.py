import os

import airsim
import cv2
import numpy as np
import torch
import time
from pathlib import Path


# 加载YOLOv5模型
def load_model():
    # 加载YOLOv5模型 (使用预训练的YOLOv5s)
    model = torch.hub.load('.', 'custom', path='/weights/yolov5s.pt', source='local')
    # 设置推理参数
    model.conf = 0.25  # 置信度阈值
    model.iou = 0.45  # NMS IOU阈值
    return model


def main():
    # 初始化AirSim客户端
    client = airsim.MultirotorClient()
    client.confirmConnection()
    print("已连接到AirSim")

    # 加载YOLOv5模型
    print("正在加载YOLOv5模型...")
    model = load_model()
    print("模型加载完成")

    # 创建视频窗口
    cv2.namedWindow("AirSim YOLOv5检测", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("AirSim YOLOv5检测", 1280, 720)

    # 性能监控变量
    frame_count = 0
    start_time = time.time()
    fps = 0

    try:
        while True:
            # 获取图像
            response = client.simGetImage("fpv_cam", airsim.ImageType.Scene)

            # 解码为OpenCV图像
            img_data = np.frombuffer(response, dtype=np.uint8)
            frame = cv2.imdecode(img_data, cv2.IMREAD_COLOR)

            if frame is None or frame.size == 0:
                print("获取图像失败，重试中...")
                continue

            # 使用YOLOv5进行目标检测
            results = model(frame)

            # 渲染检测结果
            rendered_frame = results.render()[0]  # 获取渲染后的图像

            # 计算并显示FPS
            frame_count += 1
            elapsed_time = time.time() - start_time
            if elapsed_time >= 1.0:  # 每秒更新一次FPS
                fps = frame_count / elapsed_time
                frame_count = 0
                start_time = time.time()

            # 在图像上显示FPS
            cv2.putText(rendered_frame, f"FPS: {fps:.1f}", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

            # 显示检测结果
            cv2.imshow("AirSim YOLOv5检测", rendered_frame)

            # 按ESC键退出
            if cv2.waitKey(1) & 0xFF == 27:
                break

    except KeyboardInterrupt:
        print("程序被用户中断")
    finally:
        cv2.destroyAllWindows()
        print("程序已退出")


if __name__ == "__main__":
    main()
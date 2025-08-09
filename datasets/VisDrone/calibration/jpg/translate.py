import cv2
import numpy as np
import os


def convert_images_to_bin():
    """
    一键转换当前目录下的图片为 (1, 3, 640, 640) 维度的 uint8 二进制文件
    """
    output_dir = "calibration_data_uint8"  # 修改目录名
    os.makedirs(output_dir, exist_ok=True)

    img_exts = ('.jpg', '.jpeg', '.png', '.bmp')
    img_files = [f for f in os.listdir('.') if f.lower().endswith(img_exts)]

    if not img_files:
        print("错误：当前目录未找到图片文件！")
        return

    print(f"开始转换：共发现 {len(img_files)} 张图片")
    print(f"输出维度: (1, 3, 640, 640) | 数据类型: uint8")  # 修改数据类型
    print(f"输出目录: {os.path.abspath(output_dir)}")

    for i, filename in enumerate(img_files):
        try:
            # 1. 读取图片 (BGR格式)
            img = cv2.imread(filename)
            if img is None:
                raise ValueError(f"无法读取图片: {filename}")

            # 2. 调整尺寸为 640x640
            resized = cv2.resize(img, (640, 640))

            # 3. 直接使用 uint8 类型（不再进行归一化偏移）
            # 原始像素值范围 0-255 直接对应 uint8
            uint8_img = resized.astype(np.uint8)  # 确保类型为 uint8

            # 4. 维度转换: HWC → CHW → 添加批次维度
            chw = np.transpose(uint8_img, (2, 0, 1))  # [3, 640, 640]
            nchw = np.expand_dims(chw, axis=0)  # [1, 3, 640, 640]

            # 5. 保存为二进制文件
            bin_path = os.path.join(output_dir, f"{i}.bin")
            nchw.tofile(bin_path)
            print(f"已转换: {filename} → {bin_path} (值域: {np.min(uint8_img)} ~ {np.max(uint8_img)})")

        except Exception as e:
            print(f"处理失败 {filename}: {str(e)}")

    print("\n转换完成！")


if __name__ == "__main__":
    convert_images_to_bin()
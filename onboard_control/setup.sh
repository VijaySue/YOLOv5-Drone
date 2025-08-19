#!/bin/bash
# 无人机目标检测与PX4控制系统 - 设置脚本
# 此脚本用于设置权限和准备环境，不安装依赖

echo "开始设置无人机目标检测与PX4控制系统..."

# 设置脚本执行权限
echo "设置脚本执行权限..."
chmod +x custom_px4_startup.sh

# 创建日志目录
echo "创建日志目录..."
mkdir -p logs

# 检查环境
echo "检查环境..."
if command -v python3 &> /dev/null; then
    echo "✓ Python3 已安装"
else
    echo "✗ Python3 未安装，请先安装Python3"
    exit 1
fi

if command -v ros2 &> /dev/null; then
    echo "✓ ROS2 已安装"
else
    echo "✗ ROS2 未安装，请先安装ROS2"
    exit 1
fi

if python3 -c "import mavsdk" &> /dev/null; then
    echo "✓ MAVSDK Python库已安装"
else
    echo "✗ MAVSDK Python库未安装，请先安装MAVSDK Python库"
    exit 1
fi

if command -v mavsdk_server &> /dev/null; then
    echo "✓ MAVSDK服务器已安装"
else
    echo "✗ MAVSDK服务器未安装，请先安装MAVSDK服务器"
    exit 1
fi

echo "环境检查完成"
echo "设置完成！现在可以运行系统了。"
echo "使用方法："
echo "1. 启动系统：python3 main.py"
echo "2. 手动启动MAVSDK服务器：./custom_px4_startup.sh [连接类型] [连接地址]"
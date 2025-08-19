#!/bin/bash
# 自定义PX4启动脚本 - 用于在开发板上启动MAVSDK服务器
# 使用方法: ./custom_px4_startup.sh [连接类型] [连接地址]
# 例如: ./custom_px4_startup.sh serial /dev/ttyACM0
#      ./custom_px4_startup.sh udp 192.168.1.10:14540

# 默认参数
CONNECTION_TYPE=${1:-"serial"}
CONNECTION_ADDRESS=${2:-"/dev/ttyACM0"}
MAVSDK_SERVER_PORT=50051

# 检查MAVSDK服务器是否已安装
if ! command -v mavsdk_server &> /dev/null; then
    echo "错误: MAVSDK服务器未安装。请先安装MAVSDK服务器。"
    exit 1
fi

# 构建连接URL
if [ "$CONNECTION_TYPE" = "serial" ]; then
    CONNECTION_URL="serial://$CONNECTION_ADDRESS:921600"
elif [ "$CONNECTION_TYPE" = "udp" ]; then
    CONNECTION_URL="udp://$CONNECTION_ADDRESS"
else
    echo "错误: 不支持的连接类型 '$CONNECTION_TYPE'。支持的类型: serial, udp"
    exit 1
fi

# 启动MAVSDK服务器
echo "启动MAVSDK服务器: $CONNECTION_URL (端口: $MAVSDK_SERVER_PORT)"
mavsdk_server -p $MAVSDK_SERVER_PORT $CONNECTION_URL
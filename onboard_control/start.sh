#!/bin/bash
# 无人机目标检测与PX4控制系统 - 快速启动脚本

# 检查是否需要显示帮助信息
if [ "$1" == "-h" ] || [ "$1" == "--help" ]; then
    echo "无人机目标检测与PX4控制系统 - 快速启动脚本"
    echo "用法: ./start.sh [选项]"
    echo "选项:"
    echo "  -s, --simple    启动简化版控制系统 (使用drone_controller.py)"
    echo "  -f, --full      启动完整版控制系统 (使用onboard_drone_control.py)"
    echo "  -m, --mavsdk    仅启动MAVSDK服务器"
    echo "  -h, --help      显示此帮助信息"
    exit 0
fi

# 默认使用简化版控制系统
MODE="simple"

# 解析命令行参数
while [[ $# -gt 0 ]]; do
    case $1 in
        -s|--simple)
            MODE="simple"
            shift
            ;;
        -f|--full)
            MODE="full"
            shift
            ;;
        -m|--mavsdk)
            MODE="mavsdk"
            shift
            ;;
        *)
            echo "未知选项: $1"
            echo "使用 './start.sh --help' 查看帮助信息"
            exit 1
            ;;
    esac
done

# 根据模式启动系统
if [ "$MODE" == "simple" ]; then
    echo "启动简化版控制系统..."
    python3 main.py
elif [ "$MODE" == "full" ]; then
    echo "启动完整版控制系统..."
    python3 onboard_drone_control.py
elif [ "$MODE" == "mavsdk" ]; then
    echo "仅启动MAVSDK服务器..."
    # 检查设备类型
    if [ -e "/dev/ttyACM0" ]; then
        ./custom_px4_startup.sh serial /dev/ttyACM0
    elif [ -e "/dev/ttyUSB0" ]; then
        ./custom_px4_startup.sh serial /dev/ttyUSB0
    else
        echo "未找到串口设备，尝试使用UDP连接..."
        ./custom_px4_startup.sh udp 127.0.0.1:14540
    fi
fi
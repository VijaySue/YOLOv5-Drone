# 无人机目标检测与PX4控制系统

## 文件结构

```
onboard_control/
├── main.py                 # 主启动脚本
├── config.py               # 配置模块
├── px4_connector.py        # PX4连接器模块
├── drone_controller.py     # 无人机控制器模块（简化版）
├── onboard_drone_control.py # 板载无人机控制模块（完整版）
├── target_tracking.py      # 目标跟踪模块
├── message_receiver.py     # YOLO识别结果接收模块
├── custom_px4_startup.sh   # PX4启动脚本（Linux环境）
├── setup.sh                # 环境设置脚本
├── start.sh                # 快速启动脚本
└── README.md               # 说明文档
```

## 功能模块说明

1. **main.py**: 主启动脚本，负责初始化系统并启动各个模块
2. **config.py**: 配置模块，负责加载和管理系统配置
3. **px4_connector.py**: PX4连接器模块，负责与PX4飞控通信
4. **drone_controller.py**: 无人机控制器模块，负责目标检测和飞行控制（简化版）
5. **onboard_drone_control.py**: 板载无人机控制模块，提供完整的控制功能（完整版）
6. **target_tracking.py**: 目标跟踪模块，负责计算目标位置和控制命令
7. **message_receiver.py**: YOLO识别结果接收模块，用于接收和显示YOLO识别结果
8. **custom_px4_startup.sh**: PX4启动脚本，用于在Linux环境下启动MAVSDK服务器
9. **setup.sh**: 环境设置脚本，用于设置权限和检查环境
10. **start.sh**: 快速启动脚本，支持多种启动模式

## 部署步骤

1. 将整个`onboard_control`文件夹复制到开发板上
2. 运行设置脚本：
   ```bash
   chmod +x setup.sh
   ./setup.sh
   ```
3. 使用快速启动脚本启动系统：
   ```bash
   chmod +x start.sh
   ./start.sh
   ```

## 启动选项

快速启动脚本`start.sh`支持以下选项：

```bash
# 启动简化版控制系统（默认）
./start.sh -s
./start.sh --simple

# 启动完整版控制系统
./start.sh -f
./start.sh --full

# 仅启动MAVSDK服务器
./start.sh -m
./start.sh --mavsdk

# 显示帮助信息
./start.sh -h
./start.sh --help
```

## 手动启动MAVSDK服务器

如果需要手动启动MAVSDK服务器，可以使用以下命令：

```bash
# 使用串口连接
./custom_px4_startup.sh serial /dev/ttyACM0

# 使用UDP连接
./custom_px4_startup.sh udp 192.168.1.10:14540
```

## 系统功能

1. **目标检测与跟踪**：系统可以检测和跟踪指定类型的目标（默认为"person"）
2. **自动控制**：根据检测到的目标位置，自动控制无人机进行跟踪
3. **通道控制**：通过遥控器的辅助通道开关（通常是通道5）来控制识别功能的开启和关闭
4. **日志记录**：系统会记录运行日志，方便排查问题

## 常见问题排查

1. **MAVSDK服务器连接失败**：
   - 检查飞控是否正常连接
   - 检查串口设备名称是否正确
   - 尝试手动启动MAVSDK服务器：`./start.sh -m`

2. **未检测到目标**：
   - 确认ROS2环境正常
   - 确认有节点发布YOLO识别结果到`/hobot_dnn_detection`话题
   - 检查`config.py`中的目标类型设置是否正确

3. **控制命令无效**：
   - 检查飞控是否已解锁
   - 检查飞控是否处于OFFBOARD模式
   - 检查`config.py`中的速度限制设置

## 注意事项

1. 系统默认使用串口连接PX4飞控
2. 在Linux系统上默认使用`/dev/ttyACM0`作为串口设备
3. 在Windows系统上默认使用`COM3`作为串口设备
4. 系统需要ROS2环境支持，并且需要有节点发布YOLO识别结果到`/hobot_dnn_detection`话题
5. 确保所有脚本都有执行权限：`chmod +x *.sh`

# MAVSDK服务器使用说明

## 问题背景

在运行`drone_detect_with_px4.py`脚本时，你需要先启动MAVSDK服务器，否则会遇到以下错误：

```
This installation does not provide an embedded 'mavsdk_server' binary.
```

## 使用方法

### 步骤1：下载MAVSDK服务器

如果你还没有下载MAVSDK服务器，请从以下地址下载：
https://github.com/mavlink/MAVSDK/releases

选择适合你系统的版本（Windows、macOS或Linux）。

### 步骤2：启动MAVSDK服务器

打开命令行终端，运行以下命令启动MAVSDK服务器：

```bash
# 将路径替换为你下载的mavsdk_server位置
path/to/mavsdk_server -p 50051
```

### 步骤3：运行无人机检测程序

在另一个终端窗口中，运行无人机检测程序：

```bash
python drone_detect_with_px4.py
```

## 配置说明

`drone_detect_with_px4.py`和`px4_control.py`已经配置为连接到本地MAVSDK服务器：

```python
# 在px4_control.py中
self.drone = System(mavsdk_server_address=mavsdk_server_address, port=mavsdk_server_port)
```

默认连接参数：
- 服务器地址：localhost
- 端口：50051

如果你需要修改这些参数，请编辑`px4_control.py`文件中的`PX4Controller`类的初始化方法。

## 按键控制

程序运行后，可以使用以下按键控制：

- N：切换导航模式
- P：切换PX4控制
- R：返航
- L：降落
- S：保存截图
- ESC：退出程序
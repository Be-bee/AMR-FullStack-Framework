# AMR-FullStack-Framework: 异构全栈自主移动机器人系统

![C++](https://img.shields.io/badge/C++-11%2F14-blue.svg)
![ROS2](https://img.shields.io/badge/ROS2-Humble-green.svg)
![STM32](https://img.shields.io/badge/STM32-C-orange.svg)

## 1. 项目简介
本项目是一套从底层控制到上层感知导航的**全栈差速移动机器人（AMR）架构**。系统采用“STM32 下位机高频控制 + Jetson Orin NX 上位机感知导航”的异构解耦设计，重点解决了高频串口通信阻塞、大容量传感器数据传输延迟以及多源数据时间戳同步等底层系统级痛点。

## 2. 核心亮点特性 (Key Features)

- **底层异步通信重构**：弃用传统中断直连，在 STM32 端基于**生产者-消费者模型**与**环形缓冲区（Ring Buffer**重构串口收发逻辑，彻底消除高频反馈导致的粘包与指令阻塞，实现毫秒级闭环。
- **内存零拷贝（Zero-copy）**：在 ROS2 节点间严格推行进程内通信（IPC），利用 `std::shared_ptr` 传递大容量点云与深度图像，规避数据深拷贝导致的 CPU 负载激增与 TF 树断裂。
- **多源时间对齐与 SLAM 部署**：自定义 C++ 数据预处理节点，实现激光雷达、相机与里程计的时间戳严格对齐。利用 Docker 解决复杂依赖环境，在 ARM 架构下成功部署 ORB-SLAM3 与 Nav2 导航栈。

## 3. 硬件与系统架构 (Hardware BOM)

- **上位机（大脑）**：NVIDIA Jetson Orin NX (Ubuntu 22.04 + ROS2 Humble)
- **下位机（小脑）**：STM32F4/STM32L 系列主控 (C语言底层驱动)
- **核心执行器**：1:600 GMR 高精度减速电机 + 高频 PID 速度环控制
- **感知传感器**：单线激光雷达、深度相机、六轴 IMU
- **供电管理**：引入 12V-19V 宽压升压转换模块，保障高算力模式下的瞬态稳定供电。

## 4. 工程目录结构

```text
AMR-FullStack-Framework/
├── stm32_firmware/         # 下位机固件源码 (C语言)
│   ├── Drivers/
│   │   ├── BSP/            # 自研底层外设驱动 (电机控制、编码器、PID算法、串口通信等)
│   │   ├── SYSTEM/         # 系统级延时与高级串口调度
│   │   └── STM32F4xx_HAL_Driver/ # 官方 HAL 库
│   ├── Projects/           # Keil MDK 工程配置文件
│   └── User/               # 顶层业务逻辑 (main.c, 核心中断处理逻辑)
├── ros2_ws/                # [控制与驱动] ROS2 核心硬件工作空间
│   └── src/
│       ├── smartcar_pkg/         # 核心底盘控制、运动解算与融合节点
│       ├── smartcar_interfaces/  # 自定义 ROS2 消息接口 (如 CarStatus)
│       ├── LSLIDAR_X_ROS2/       # 镭神单线激光雷达驱动
│       ├── ros2_astra_camera/    # 深度相机 ROS2 驱动
│       └── wit_ros2_imu/         # 六轴 IMU 驱动
└── ORB-SLAM3-ROS2-Docker/  # [感知与建图] 视觉 SLAM 算法工作空间
    ├── ORB_SLAM3/          # 原生 ORB-SLAM3 核心算法库
    ├── orb_slam3_ros2_wrapper/   # ORB-SLAM3 的 ROS2 节点封装 (处理零拷贝与时间戳对齐)
    ├── orb_slam3_map_generator/  # 点云地图生成与拼接工具
    └── docker-compose.yml        # ARM 架构下的容器化部署脚本
```

## 5. 快速运行 (Quick Start)

本项目采用模块化启动机制，需分别启动底层驱动、传感器感知与上层算法容器。

### 步骤一：下位机与基础节点部署
使用 Keil5 或 STM32CubeIDE 打开 `stm32_firmware` 工程，编译并烧录至主控板。

**上位机部署：**
```bash
# 进入工作空间并执行构建
cd ros2_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 加载环境变量并启动底盘与传感器节点开始2D建图
source install/setup.bash
ros2 launch smartcar_pkg all_system.launch.py

# 启动导航节点或orb-slam3底层节点
ros2 launch smartcar_pkg navigation.launch.py
ros2 launch smartcar_pkg orb_slam_all.launch.py
```

### 步骤二：启动 ORB-SLAM3 算法容器 (Docker)
```bash
# 1. 进入 Docker 部署目录
cd ORB-SLAM3-ROS2-Docker

# 2. 后台启动容器 (基于 docker-compose)
docker-compose up -d

# 3. 进入容器内部的终端交互界面
docker exec -it orb_slam3 bash

# 4. 在容器内加载环境并启动 SLAM 节点
source /ros_env_vars.sh  # 或 source install/setup.bash
ros2 launch orb_slam3_ros2_wrapper unirobot.launch.py
```

## 6. 运行效果展示

<div align="center">
  <table border="0">
    <tr>
      <td align="center"><b>实机硬件效果</b></td>
      <td align="center"><b>ORB-SLAM3 运行效果</b></td>
    </tr>
    <tr>
      <td><img src="https://github.com/user-attachments/assets/75ec6c66-8a89-46c9-86b0-00c529c1be07" width="400"/></td>
      <td><img src="https://github.com/user-attachments/assets/a3891e90-bc22-461a-8709-a2a6f1e29a5b" width="400"/></td>
    </tr>
  </table>
</div>

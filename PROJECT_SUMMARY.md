# MOSAS AutoAim Dart — 项目总结文档

## 1. 项目概述

**MOSAS AutoAim Dart** 是一个基于 **ROS 2 Humble** 的自动瞄准系统，专为 RoboMaster 比赛中的飞镖（Dart）机构设计。系统通过海康工业相机采集 Bayer Raw 图像，实时检测目标上的绿色 LED 灯点，利用 PID 控制器驱动云台通过 CAN 总线与下位机通信，实现自动跟踪与锁定发射。

**核心能力：**
- 25m 距离外的绿色 LED 灯点实时检测（Bayer Raw 域处理）
- 亚像素精度质心定位与偏航角解算
- 基于 PID 的云台速度闭环控制
- 四状态瞄准状态机（LOST → TRACKING → VERIFYING → LOCKED）
- CAN 总线通信与下位机状态管理
- 比赛全程 rosbag2 数据录制与系统监控

---

## 2. 系统架构

```
┌─────────────────────────────────────────────────────────────────┐
│                    ComposableNodeContainer ("autoaim")           │
│                                                                 │
│  ┌──────────────┐   /image_raw    ┌────────────────────────┐   │
│  │ HikCameraNode │ ──────────────→ │  GreenDotDetectNode    │   │
│  │  (海康相机)    │                │  (绿点检测)             │   │
│  └──────────────┘                 │                        │   │
│        │                          │  /detections/green_dots │   │
│        │ /save_frame              └──────────┬─────────────┘   │
│        ↓                                     ↓                 │
│  ┌──────────────┐                 ┌────────────────────────┐   │
│  │ SaveFrameNode │                 │    CanSerialNode       │   │
│  │  (rosbag录制)  │                 │  (CAN通信 + PID控制)   │   │
│  └──────────────┘                 └──────────┬─────────────┘   │
│                                              │                 │
│  ┌──────────────┐                            │ CAN Bus         │
│  │SystemMonitor  │ ← /can_hardware_state ←───┘                 │
│  │  (系统监控)    │ ← /detections/green_dots                   │
│  └──────────────┘                                              │
└─────────────────────────────────────────────────────────────────┘
```

所有节点以 **组件（Composable Node）** 形式加载到同一个容器中，启用 **进程内通信（intra-process）**，避免序列化/反序列化开销，最大化降低延迟。

---

## 3. 功能模块详解

### 3.1 hik_publisher — 海康相机驱动

| 文件 | 说明 |
|------|------|
| [HikCameraNode.cpp](src/hik_publisher/src/HikCameraNode.cpp) | 相机节点实现 |
| [HikCameraNode.hpp](src/hik_publisher/include/hik_publisher/HikCameraNode.hpp) | 头文件 |

**功能：**
- 通过海康 MV SDK 枚举并打开 USB/GigE 工业相机
- 强制输出 **BayerRG8** 格式，发布 `/image_raw`（单通道 Bayer Raw）
- 按需转换为 RGB8 发布 `/save_frame`（仅当有订阅者时才转换，零拷贝优化）
- 支持动态调节曝光时间（`exposure_time`）和增益（`gain`）
- 独立抓取线程，失败 100 帧自动重置

### 3.2 detect_base — 绿色灯点检测

| 文件 | 说明 |
|------|------|
| [GreenDotDetect.hpp](src/detect_base/include/detect_base/GreenDotDetect.hpp) | 检测算法核心类 |
| [GreenDotDetect.cpp](src/detect_base/src/GreenDotDetect.cpp) | 算法实现 |
| [GreenDotDetectNode.hpp](src/detect_base/include/detect_base/GreenDotDetectNode.hpp) | ROS 节点封装 |
| [GreenDotDetectNode.cpp](src/detect_base/src/GreenDotDetectNode.cpp) | 节点实现 |
| [Dot.hpp](src/detect_base/include/detect_base/Dot.hpp) | 目标数据结构 |

**检测流程（6 步筛选）：**

1. **Bayer 降维**：从 BayerRG8 中提取绿色通道能量，生成半分辨率灰度图
2. **物理 ROI 预测**：基于相机高度、目标高度、距离参数计算绿点预期位置，生成搜索条带
3. **二值化 + 膨胀**：对 ROI 区域做阈值分割和形态学膨胀
4. **轮廓检测 + 多级筛选**：
   - **面积筛选**：过滤过大/过小的连通域
   - **长宽比筛选**：排除形状异常的目标
   - **圆形度筛选**：排除非圆形目标
   - **亮度峰值筛选**：排除暗区域
   - **颜色比率验证**：在 Bayer 域计算 G/R 和 G/B 比率，排除白光等干扰
5. **亚像素质心计算**：灰度重心法实现亚像素精度定位
6. **去畸变 + 偏航角解算**：使用相机内参去畸变，计算目标偏航角

**多目标处理：** 当检测到多个候选目标时，保留 Y 坐标最接近理论值的目标。

**动态参数：** 支持通过 ROS 2 参数服务器实时调整所有检测阈值，无需重启。

### 3.3 can_serial — CAN 总线通信与控制

| 文件 | 说明 |
|------|------|
| [CanSerialCore.hpp](src/can_serial/include/can_serial/CanSerialCore.hpp) | CAN 底层通信类 |
| [CanSerialCore.cpp](src/can_serial/src/CanSerialCore.cpp) | CAN 收发实现 |
| [CanSerialNode.hpp](src/can_serial/include/can_serial/CanSerialNode.hpp) | ROS 节点头文件 |
| [CanSerialNode.cpp](src/can_serial/src/CanSerialNode.cpp) | 节点实现（状态机 + PID） |
| [ScrewPid.hpp](src/can_serial/include/can_serial/ScrewPid.hpp) | 增量式 PID 控制器 |

**CAN 通信协议：**

| 方向 | CAN ID | 数据格式 |
|------|--------|----------|
| TX（发送） | 0x106 | [detected, speed_H, speed_L, 0, fire, 0, 0, 0] |
| RX（接收） | 0x100 | [0, 0, 0, calibrated, 0, game_status, fire_count, send_fire] |

**瞄准状态机（AimState）：**

```
  ┌─────────┐   误差<死区   ┌───────────┐   连续200帧锁定  ┌────────┐
  │ TRACKING │ ──────────→ │ VERIFYING │ ──────────────→ │ LOCKED │
  │ (跟踪)   │ ←────────── │ (验证中)   │    验证失败      │ (锁定)  │
  └─────────┘   假锁定     └───────────┘               └────────┘
       ↑                                                        │
       │              误差 > 死区×1.5                             │
       └────────────────────────────────────────────────────────┘
       
  任意状态 ——目标丢失>5帧——→ LOST ——目标重现——→ TRACKING
```

- **TRACKING**：PID 计算速度，驱动云台跟踪目标
- **VERIFYING**：速度归零，连续采集 200 帧误差验证是否真正对准
- **LOCKED**：速度归零，发送开火指令
- **LOST**：目标丢失，速度归零，等待目标重现

**PID 控制器：** 增量式 PID，带积分抗饱和（限制为最大输出的 20%）和死区处理。支持运行时动态调整 Kp/Ki/Kd 参数。

### 3.4 save_frame — 数据录制

| 文件 | 说明 |
|------|------|
| [SaveFrameNode.cpp](src/save_frame/src/SaveFrameNode.cpp) | 录制节点实现 |

**功能：**
- 使用 rosbag2 录制图像和检测结果，支持 **zstd 压缩**
- 按比赛阶段自动启停（`game_status == 4` 开始，`== 5` 停止）
- 间隔取帧（按帧数间隔或时间间隔）
- 磁盘空间管理：自动清理最旧的 bag 文件，单文件最大 1GB，总容量上限 50GB
- 录制时自动保存当前 detect 参数快照（`detect_params.yaml`）

### 3.5 system_monitor — 系统监控

| 文件 | 说明 |
|------|------|
| [SystemMonitorNode.cpp](src/system_monitor/src/SystemMonitorNode.cpp) | 监控节点实现 |

**功能：**
- 监控 CAN 硬件状态（ONLINE / WARNING / PASSIVE / BUS_OFF / IF_DOWN / NO_SLAVE / TIMEOUT）
- 监控绿灯检测状态（DETECTED / LOST / NO_DATA）
- 带时间戳的日志记录到文件
- 启动 3 秒宽限期，避免 DDS 连接未建立时的误报

### 3.6 autoaim_interfaces — 自定义消息

| 文件 | 说明 |
|------|------|
| [GreenDot.msg](src/autoaim_interfaces/msg/GreenDot.msg) | 绿点检测结果消息 |

```
std_msgs/Header header
float64 x           # 去畸变后的归一化平面坐标 x
float64 y           # 去畸变后的归一化平面坐标 y
float64 angle_yaw   # 偏航角（度）
float64 d_pixel     # 与标定像素点的像素差
```

### 3.7 mosas_bringup — 启动与配置

| 文件 | 说明 |
|------|------|
| [start.launch.py](src/mosas_bringup/launch/start.launch.py) | 主启动文件 |
| [camera_params.yaml](src/mosas_bringup/config/camera_params.yaml) | 相机参数 |
| [base_detect.yaml](src/mosas_bringup/config/base_detect.yaml) | 检测参数 |
| [can_serial.yaml](src/mosas_bringup/config/can_serial.yaml) | PID 参数 |
| [system_monitor_params.yaml](src/mosas_bringup/config/system_monitor_params.yaml) | 监控参数 |
| [save_frame.yaml](src/mosas_bringup/config/save_frame.yaml) | 录制参数 |

---

## 4. 数据流

```
海康相机 (BayerRG8)
    │
    ▼
/image_raw ──→ GreenDotDetectNode ──→ /detections/green_dots ──→ CanSerialNode
                    │                                                  │
                    │ (debug模式)                                      │ (CAN TX)
                    ▼                                                  ▼
              OpenCV 窗口                                      CAN Bus → 下位机
              (可视化调试)                                     CAN Bus ← 下位机
                                                                     │
                                                                     ▼
                                                              /game_status
                                                              /fire_count
                                                              /can_hardware_state
                                                                     │
                                                                     ▼
                                                              SystemMonitorNode
                                                              (日志记录)

/image_raw ──→ SaveFrameNode ──→ rosbag2 文件 (zstd 压缩)
/save_frame ──→ SaveFrameNode
/detections/green_dots ──→ SaveFrameNode
```

---

## 5. 部署与运行

### 5.1 环境要求

- **操作系统**：Ubuntu 22.04 (ARM64 / x86_64)
- **ROS 2**：Humble Hawksbill
- **依赖库**：OpenCV、海康 MV SDK、Boost.Asio、rosbag2（含 zstd 压缩插件）
- **硬件**：海康工业相机（USB/GigE）、CAN 接口（can0）

### 5.2 构建

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 5.3 启动

```bash
# 直接启动
ros2 launch mosas_bringup start.launch.py

# 通过启动脚本（带 5 秒延迟等待系统就绪）
./start_dart.sh
```

### 5.4 关键参数调优

| 参数 | 位置 | 说明 |
|------|------|------|
| `detect.v_low` | base_detect.yaml | 绿色通道亮度阈值，根据曝光调整 |
| `detect.min_gr_ratio` | base_detect.yaml | G/R 比率阈值，核心抗干扰参数 |
| `detect.distance` | base_detect.yaml | 目标距离（mm），影响 ROI 预测 |
| `detect.calibrated_pixel_x` | base_detect.yaml | 标定像素点 x 坐标 |
| `Kp / Ki / Kd` | can_serial.yaml | PID 控制参数 |
| `deadzone` | can_serial.yaml | 死区像素阈值 |

---

## 6. 项目目录结构

```
mosas_autoaim_dart/
├── start_dart.sh                # 启动脚本
├── src/
│   ├── autoaim_interfaces/      # 自定义消息定义 (GreenDot.msg)
│   ├── can_serial/              # CAN 总线通信 + PID 控制
│   │   ├── include/can_serial/
│   │   │   ├── CanSerialCore.hpp
│   │   │   ├── CanSerialNode.hpp
│   │   │   └── ScrewPid.hpp
│   │   └── src/
│   │       ├── CanSerialCore.cpp
│   │       └── CanSerialNode.cpp
│   ├── detect_base/             # 绿点检测算法
│   │   ├── include/detect_base/
│   │   │   ├── Dot.hpp
│   │   │   ├── GreenDotDetect.hpp
│   │   │   └── GreenDotDetectNode.hpp
│   │   └── src/
│   │       ├── GreenDotDetect.cpp
│   │       └── GreenDotDetectNode.cpp
│   ├── hik_publisher/           # 海康相机驱动
│   │   ├── include/hik_publisher/
│   │   │   └── HikCameraNode.hpp
│   │   └── src/
│   │       └── HikCameraNode.cpp
│   ├── mosas_bringup/           # 启动文件与配置
│   │   ├── config/
│   │   │   ├── base_detect.yaml
│   │   │   ├── camera_params.yaml
│   │   │   ├── can_serial.yaml
│   │   │   ├── save_frame.yaml
│   │   │   └── system_monitor_params.yaml
│   │   └── launch/
│   │       └── start.launch.py
│   ├── save_frame/              # rosbag2 数据录制
│   │   ├── include/save_frame/
│   │   │   └── SaveFrameNode.hpp
│   │   └── src/
│   │       └── SaveFrameNode.cpp
│   ├── system_monitor/          # 系统状态监控
│   │   ├── include/system_monitor/
│   │   │   └── SystemMonitorNode.hpp
│   │   └── src/
│   │       └── SystemMonitorNode.cpp
│   ├── calibrate/               # 标定工具
│   │   └── get_pixel.py
│   └── demo_test/               # 测试节点
```

---

## 7. 技术特点

1. **Bayer Raw 域处理**：直接在 Bayer 域提取绿色通道能量，避免完整 ISP 解码，显著降低延迟
2. **物理 ROI 预测**：基于相机-目标几何关系动态计算搜索区域，减少无效计算
3. **六级筛选漏斗**：面积 → 长宽比 → 圆形度 → 亮度 → 颜色比率 → 亚像素定位，层层过滤干扰
4. **进程内通信**：ComposableNode + intra-process，消息传递零拷贝
5. **四状态状态机**：TRACKING → VERIFYING → LOCKED 的渐进式确认机制，避免误触发
6. **自适应发射**：支持变 yaw 发射模式，通过 `fire_count` 动态偏移瞄准点
7. **全链路监控**：CAN 硬件状态、检测状态、磁盘空间全方位监控与日志记录

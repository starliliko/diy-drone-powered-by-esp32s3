# DIY-Drone

> 基于 ESP-Drone 二次开发的室内无刷四旋翼无人机，涵盖飞控固件、机架设计与地面站全链路。

本项目以 Espressif [ESP-Drone](https://github.com/espressif/esp-drone) 飞控工程为基础，将原有微型有刷方案重构为 **更大轴距、无刷电机驱动** 的四旋翼平台，并围绕该平台完成了飞控适配、传感器链路优化、安全机制完善、机架结构设计以及地面站调试闭环搭建。

## 项目亮点

| 方向 | 内容 |
|------|------|
| **飞控适配** | 基于 ESP32-S3 / ESP-IDF / FreeRTOS，对 ESP-Drone 飞控架构进行重构与平台适配 |
| **传感器链路** | 接入 BMI088（SPI）、MS5611 与 QMC5883P（I2C）、MTF01（UART），完成中断驱动采集、零偏校准、低通 / 陷波滤波 |
| **状态估计与控制** | 卡尔曼估计器、PID 级联控制、多飞行模式（姿态 / 定高 / 定点）、多控制源优先级切换 |
| **安全机制** | 遥控失联降级、控制源超时切换、解锁保护、异常紧急停机 |
| **机架设计** | Autodesk Inventor 建模 → 3D 打印打样 → 实机装配 → 结构迭代 |
| **地面站** | Node.js + WebSocket，实时遥测、3D 姿态可视化、远程控制、电机测试 |

## 仓库结构

```text
DIY-DRONE/
├── docs/                  # 整机架构、项目状态与测试验证
├── hardware/              # 飞控板设计、硬件文档与生产资料
├── mechanical/            # 机架 CAD 源文件、导出图纸、打印件
│   ├── 机架 v1.0/         #   第一版机架与打印文件
│   ├── 机架 v2.0 测试版本/ #   第二版结构测试与飞控盒
│   └── 预览图/            #   各版本渲染与装配预览
├── media/                 # 实机照片与测试视频
├── software/
│   ├── firmware/          # 飞控固件（ESP-IDF 工程）
│   └── groundstation/     # 地面站（Node.js）
├── LICENSE
└── README.md
```

## 系统架构

```text
┌──────────────┐  TCP/WiFi   ┌──────────────┐  WebSocket  ┌──────────────┐
│   ESP32-S3   │ ──────────▶ │  Node.js     │ ──────────▶ │   浏览器      │
│   飞控固件    │ ◀────────── │  地面站服务    │ ◀────────── │   Web UI     │
└──────────────┘   控制指令   └──────────────┘   操作指令   └──────────────┘
       │
       ├── BMI088（SPI）· 加速度 / 陀螺仪
       ├── MS5611（I2C）· 气压与高度估计
       ├── QMC5883P（I2C）· 磁航向
       ├── MTF01（UART）· 光流与测距
       └── SBUS 遥控器 · 最高优先级控制源
```

### 飞控固件 — `software/firmware/`

- 传感器驱动与中断采集
- 卡尔曼状态估计、PID 级联控制
- 多飞行模式（姿态稳定 / 定高 / 定点）
- 多控制源优先级管理（SBUS > TCP > CRTP）
- 失联降级、解锁保护、紧急停机等安全链路

### 地面站 — `software/groundstation/`

- 遥测仪表盘与 Three.js 3D 姿态可视化
- 解锁 / 起飞 / 降落 / 紧急停止 等飞行控制
- 独立电机推力测试
- WebSocket 实时双向通信

### 机架 — `mechanical/`

- Autodesk Inventor 全参数化建模
- 电机 / 桨叶 / 电池 / 电调安装适配
- 重心布局、减振结构、强度优化
- 3D 打印打样与实物装配验证

## 技术栈

| 类别 | 技术 |
|------|------|
| MCU / 平台 | ESP32-S3 |
| 固件框架 | ESP-IDF 5.5.1 · FreeRTOS |
| 传感器 | BMI088 · MS5611 · QMC5883P · MTF01 |
| 通信接口 | SPI · I2C · UART · TCP · WiFi |
| 控制与估计 | PID 级联 · 扩展卡尔曼滤波 · 多模式状态管理 |
| 地面站 | Node.js · Express · WebSocket · Three.js |
| 机械设计 | Autodesk Inventor · FDM 3D 打印 |

## 项目文档

- [项目文档索引](docs/README.md)
- [整机系统架构](docs/system-architecture.md)
- [测试与验证计划](docs/testing-and-validation.md)
- [飞控板硬件](hardware/flight-controller/README.md)
- [飞控软件文档](software/firmware/docs/README.md)
- [地面站说明](software/groundstation/README.md)
- [机械设计说明](mechanical/README.md)

## 实机展示

以下为机架 v1.0 实机：

| 顶部视角 | 侧前方视角 |
|----------|------------|
| ![机架 v1.0 实机顶部视角](media/frame-v1.0-top.jpg) | ![机架 v1.0 实机侧前方视角](media/frame-v1.0-perspective.jpg) |

[查看机架 v1.0 调试架测试视频](media/frame-v1.0-test-rig.mp4)

该视频记录机架 v1.0 在调试架上的测试过程，不作为自由飞行验证。后续将继续补充实飞视频和量化测试结果。

## 当前进展

- [x] 无刷四旋翼整机方案设计与样机装配
- [x] 飞控固件迁移、传感器接入与基础飞行功能打通
- [x] 地面站开发与调试链路搭建
- [x] 基础实飞测试
- [ ] 飞行稳定性与控制参数持续优化
- [ ] 地面站功能完善（数据记录 / 回放 / 图表）
- [ ] 机架结构持续迭代（减振、重心、安装布局）

## 声明

本项目基于 [ESP-Drone](https://github.com/espressif/esp-drone) 飞控工程进行二次开发，部分飞控架构与算法实现参考了相关开源飞控项目。本仓库重点展示在此基础上完成的平台重构、软硬件适配、整机设计与实机调试工作。

## 许可证

[GPL-3.0](LICENSE)

# DIY-Drone 项目文档

本目录存放跨越飞控、地面站和机械系统的整机级文档。各子系统的实现细节保留在对应目录中，避免项目说明与模块开发记录混在一起。

## 项目级文档

- [整机系统架构](system-architecture.md) — 硬件组成、数据流、控制链路与软件边界
- [测试与验证计划](testing-and-validation.md) — 实机图片、视频与量化结果的补充位置

## 子系统文档

- [飞控板硬件](../hardware/flight-controller/README.md)
- [飞控固件](../software/firmware/README.md)
- [飞控设计与调试文档](../software/firmware/docs/README.md)
- [地面站](../software/groundstation/README.md)
- [地面站架构](../software/groundstation/ARCHITECTURE.md)
- [机械设计](../mechanical/README.md)

## 当前硬件口径

- BMI088：SPI 加速度计与陀螺仪
- MS5611：I2C 气压计
- QMC5883P：I2C 磁力计
- MTF01：UART 光流与测距模块

早期开发记录中的上游传感器方案不代表当前实机配置。

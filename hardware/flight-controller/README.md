# Flight Controller — 飞控板

本目录保存 ESP32-S3 飞控板的嘉立创 EDA 工程、硬件说明、制造资料和机械交换模型。

## 当前状态

| 项目 | 状态 |
|------|------|
| EDA 工具 | 嘉立创 EDA 专业版 |
| 原生工程 | [`flight-controller.epro2`](flight-controller.epro2) |
| 原理图 PDF | [`schematic.pdf`](schematic.pdf) |
| PCB 图纸 PDF | [`pcb-layout.pdf`](pcb-layout.pdf) |
| BOM | 待导出 |
| PCB 坐标文件 | 待导出 |
| Gerber | 待形成稳定打板版本后导出 |
| PCB STEP | [`flight-controller.step`](flight-controller.step) |
| 实物图片 | 待补充 |

## 目录

```text
flight-controller/
├── flight-controller.epro2  # 嘉立创 EDA 原生工程
├── schematic.pdf            # 原理图
├── pcb-layout.pdf            # PCB 图纸
├── flight-controller.step   # 整板三维模型
├── manufacturing/           # 后续稳定版本的生产文件
├── images/                  # 后续补充的渲染图与实物图
└── README.md
```

## 设计沿革

飞控板第一版原理图和 PCB 由项目同学完成。在第一版基础上，我修改了部分原理图并重新设计 PCB，主要改动包括：

- 飞控板尺寸由 55 mm 缩小至 40 mm；
- PCB 由二层板升级为四层板；
- 采用双面元器件布局，在缩小尺寸的同时完成器件与接口布置。

## 与软件的关系

- 飞控固件：[software/firmware](../../software/firmware/README.md)
- 整机架构：[docs/system-architecture.md](../../docs/system-architecture.md)
- 机架与飞控盒：[mechanical](../../mechanical/README.md)

# 智网新能 | SmartGrid Vibration

**面向智慧电网输电线的自取能振动传感装置：双 nRF52832 实验平台、BLE 数据链路与模型化可视化。**

本仓库用于跨设备阅读、AI 协作开发、源码版本管理和实验记录归档。首次导入日期：2026-10-21；导入的软件基线：**R1-20260921 可靠性整改版**。此次仓库整理没有修改主从机算法、协议和普通 LabVIEW VI，也没有烧录或新增硬件实验。

> 状态边界：历史链路已跑通，不等于当前版本已完成实验验收。100Hz 是配置与调度目标；测量准确性、低频 FFT、抗混叠、自取能闭环和最终板仍待验证。动画是单测点驱动的运动状态估计，不是整根导线的真实位置重建。

## 先打开哪里

| 需求 | 入口 |
|---|---|
| 从机采集与算法 | [从机/app/main.c](从机/app/main.c)；[Keil 从机工程](从机/project/mdk5/IK52832_Slave.uvprojx) |
| 主机接收与串口透传 | [主机/app/main.c](主机/app/main.c)；[Keil 主机工程](主机/project/mdk5/IK52832_Master.uvprojx) |
| 动画启动 | [启动动画版.bat](labview上位机/动画版/启动动画版.bat)，Windows 首次运行会从 C# 源码构建 |
| 动画和正式帧解析源码 | [engine/源代码](labview上位机/动画版/engine/源代码) |
| 机器学习状态预估与智能预警 | [ml/README.md](ml/README.md)；[评估报告](ml/reports/evaluation_report.md)；[C# 实时推理](labview上位机/动画版/engine/源代码/MlPredictor.cs) |
| 当前唯一有效协议 | [01_当前协议.md](项目说明文档/结项路线与整改/01_当前协议.md) |
| 实验 CSV 与波形 | [记录目录](labview上位机/动画版/engine/实验记录)；[数据保存约定](docs/DATA.md) |
| 最近该做什么 | [行动路线图 PDF](答辩与结项总览/从现在到结项的行动路线图.pdf)；[实验室步骤](实验室串扰定位/02_现场操作.md) |
| 汇报改进成果 | [7 页成果 PPT](答辩与结项总览/项目改进成果与结项路径.pptx) |
| 新设备安装与构建 | [快速开始](docs/QUICKSTART.md) |
| AI 开发入口 | [AGENTS.md](AGENTS.md) |

## 当前数据链路

```text
MPU6050 六轴（目标 100Hz）
  → 5秒预热 + 30秒静止统计、陀螺仪零偏
  → 四元数姿态 / 坐标转换 / 重力分离
  ├─ 分析支路：非显示死区数据 → Peak/RMS → 256点 FFT
  └─ 动画支路：额外低通 → 动态 XYZ 和传感器 XYZ 均按连续十点取均值
  → 从机 BLE：W 波形20字节/10Hz + F 特征34字节/1Hz + H 健康20字节/1Hz
  → 主机严格二进制透传：UART 115200 / 8N1 / 无流控
  → PC 正式帧 CRC 解析与质量门控
  → MCU 特征显示 + 机器学习实时状态预估/5s趋势超前预警 + Y/Z 独立双视图动画 + CSV/原串口记录
```

当前从机加速度量程为 ±4g，分析高通截止频率为 0.15 Hz。完成启动标定后，削顶会清除不完整的三轴统计、频谱和均值窗口。加速度削顶期间姿态依靠有效陀螺仪传播；陀螺仪削顶后，等待连续 10 个接近 1g、角速度低于 5°/s 的样本重新建立倾角和相对航向参考。随后 Peak/RMS 需要完整 100 点，MCU FFT 需要完整 256 点。单测点绝对航向仍需独立参考。

上位机在正式 W 波形上累积 128 个连续有效点（标称 12.8 秒），按实际接收时间和 Hann 窗计算三轴合成谱，每十个新点更新，目标低频约 0.15–1 Hz。低频和 MCU 主频在同一栏并列显示。下边界仅约两个周期，采样时基、低频幅相和抗混叠衰减仍待台架验证。

Peak 表示冲击峰值，RMS 表示持续强度，FFT 表示主要频率；动态 Y/Z 波形直接驱动动画。停止后回静态基准，不声称跟踪新的静止高度。普通旧 VI 对应旧 8 字节固件，不能直接解析当前正式协议。

## 仓库组成

```text
从机/                 固件、MPU6050、姿态、滤波、特征、协议
主机/                 BLE Central、UART 透明转发
SDK/                  本项目原有 nRF5 SDK 依赖子集及许可证
labview上位机/         原有 VI、动画入口、C# 源码（含实时 ML 预估）和实验记录
ml/                   机器学习特征工程、MLP/马氏/HMM/Holt 模型训练、评估报告与流式预测工具
实验室串扰定位/        RTT诊断、离线分析、静态基准测量工具
项目说明文档/          协议、改动依据、验证与结项任务
答辩与结项总览/        PPT / PDF 成果总览和行动路线图
固件HEX/              原项目历史 HEX 快照，不能视作本次源码的新构建
data/                 原目录外4组历史手动标定记录，未作定量验真
hardware/             原始主机/6050嘉立创工程与搭建参考，非本轮板级验收
docs/                 跨设备使用、数据管理与导入依据
tools/                仓库检查、自测、数据清单和安全同步脚本
```

首次导入保留原相对路径，避免移动 SDK 导致 Keil 文件红叉；只排除 Objects/Listings、缓存、可重建 EXE 和本地备份。原项目目录未删除、未覆盖，原 README 保存在 [LOCAL_BASELINE.md](docs/LOCAL_BASELINE.md)。

## 最短使用流程

```powershell
git clone https://github.com/ningziming/smartgrid-vibration.git
cd smartgrid-vibration
powershell -NoProfile -ExecutionPolicy Bypass -File tools/check-repository.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File tools/test.ps1
```

需要有权限的 GitHub 账号才能克隆这个私有仓库。完成测试后，双击动画启动脚本，选择实际主机 COM 口和“正式协议（CRC校验）”。不要把 COM9 当作所有设备固定端口。

日常同步：开始工作前 `git pull --ff-only`，结束时运行 `tools/publish.ps1 -Message "描述本次修改或实验"`。脚本会检查、提交并推送，不会强推或自动处理冲突。实验记录不会自动上传，必须完成提交与推送。

## 验证与权属

软件检查和 CI 不能证明硬件、测量精度或供能能力达标；本次实际验证记录见 [仓库导入与验证](docs/IMPORT_REPORT.md)。GitHub 不安装 Keil/J-Link 驱动，也不替代板上联调。

仓库保持私有。原项目、Nordic SDK、第三方库和学长的 LabVIEW 资产各自保留原权利；未擅自添加 MIT 等覆盖整个项目的许可证。公开前按 [第三方说明](THIRD_PARTY_NOTICES.md)核对授权、硬件资料和实测数据。

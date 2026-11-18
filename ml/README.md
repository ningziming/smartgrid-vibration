# 智慧电网振动状态实时预估与智能预警算法 (`ml/`)

本目录实现了面向输电线自取能振动传感系统的**端到端机器学习状态预估与分级智能预警流水线**，并已与 C# 动画上位机（[`MlPredictor.cs`](../labview上位机/动画版/engine/源代码/MlPredictor.cs)）及仓库统一测试链路（[`tools/test.ps1`](../tools/test.ps1)）深度集成。

> **数据与验证边界声明（遵循 [`AGENTS.md`](../AGENTS.md)）**：
> - 本模块以**只读方式**读取 `labview上位机/动画版/engine/实验记录/` 中的历史记录，不修改任何原始 `telemetry.csv`、`animation.csv` 或 `serial.bin`。
> - 无监督本底异常检测器的均值与尺度直接拟合自实测静止窗口；多分类神经网络的物理机理参数化增强样本仅用于覆盖五类状态的决策边界，在模型元数据与报告中明确标注为合成样本，不冒充实测数据。
> - 传感器未就绪、标定未完成或姿态无效时，推理引擎自动进入硬件门控状态（`GatedByHardware`），不会将无效零值误判为“正常静止”。

## 1. 算法与模型架构

```text
W20 波形 (10Hz) + F34 特征 (1Hz) + H20 健康状态 (1Hz)
  │
  ├─► [硬件与数据质量门控] ──► (未标定 / 传感器故障 / 超时) ──► 门控待命状态
  │
  ▼
[16维因果滑动窗特征工程 StreamingFeatureExtractor]
  │  • 能量与幅值：rms_x, rms_y, rms_z, total_rms, peak_x, peak_y, peak_z, max_peak
  │  • 冲击与峰度：crest_factor_max (最大波峰因数), wave_kurtosis_yz (20点滑动窗动态波形峰度)
  │  • 频域与耦合：main_freq_hz, freq_valid_ratio, yz_energy_balance, yz_planar_coupling (椭圆耦合度)
  │  • 姿态与趋势：attitude_tilt_deg (相对初始静止姿态偏移角), rms_trend_slope_gps (滑动窗斜率)
  │
  ├──► 1. 无监督马氏距离异常检测 (MahalanobisAnomalyDetector)
  │       计算标准化马氏距离 D_M(x_t) 并映射为连续本底偏离评分 s_anom ∈ [0, 1]
  │
  ├──► 2. 双层神经网络多分类器 (MlpRegimeClassifier: 16 -> 24 ReLU -> 5 Softmax)
  │       输出 5 类运行工况后验概率：
  │       [0] Stationary (静止本底)    [1] MicroVibration (微风微振)
  │       [2] Galloping (大幅舞动)     [3] TransientImpact (瞬态冲击)
  │       [4] AttitudeTilt (姿态异常)
  │
  ├──► 3. 贝叶斯隐马尔可夫时序滤波 (MarkovRegimeTracker)
  │       融合状态转移矩阵 T 与神经网络似然，抑制单帧毛刺并保持冲击快速响应
  │
  └──► 4. Holt 双指数平滑状态空间预测 (HoltLinearForecaster)
          实时递推水平项 l_t 与趋势项 b_t，超前 H = 5.0 秒预估未来振动能量 ForecastRMS_5s
          │
          ▼
     [四级智能预警状态机：正常 (Normal) / 关注 (Attention) / 预警 (Warning) / 告警 (Critical)]
```

## 2. 目录结构

| 文件 | 说明 |
|---|---|
| [`feature_engineering.py`](feature_engineering.py) | 16 维因果滑动窗特征提取器，兼容正式协议 `W/F/H` 与旧 4 列 CSV |
| [`models.py`](models.py) | 马氏距离异常检测、双层 MLP 神经网络（支持反向传播与 Adam 训练）、HMM 时序滤波器、Holt 5s 趋势预测器与分级预警引擎 |
| [`train_and_evaluate.py`](train_and_evaluate.py) | 模型训练、按整条记录留一验证、实测静止长窗口误报率验证与渐进舞动超前预警评估脚本 |
| [`predict_recording.py`](predict_recording.py) | 命令行离线/回放流式推理工具，将逐帧预测与汇总输出到独立目录 |
| [`test_ml.py`](test_ml.py) | Python 单元测试与 Windows 下 Python/C# 逐向量预测一致性测试 |
| [`models/smartgrid_ml_model.json`](models/smartgrid_ml_model.json) | 导出的训练模型权重、归一化参数、马氏基线与训练评估元数据 |
| [`reports/evaluation_report.md`](reports/evaluation_report.md) | 自动生成的按记录留一验证与历史实测记录回放验证报告 |

## 3. 快速使用

### 3.1 运行单元测试

```bash
python3 ml/test_ml.py -v
```

### 3.2 重新训练与生成评估报告

```bash
python3 ml/train_and_evaluate.py
```

### 3.3 对任意实验记录执行流式状态预估与预警分析

```bash
python3 ml/predict_recording.py "labview上位机/动画版/engine/实验记录/20260921_172517_387_S0_静止_608367/telemetry.csv" --out /tmp/ml_analysis
```

### 3.4 C# 上位机实时状态预估与预警

启动时依次查找 EXE 同目录的 `smartgrid_ml_model.json` 和仓库中的 `ml/models/smartgrid_ml_model.json`。构建脚本把同一份 JSON 嵌入 EXE，在外部文件缺失或校验失败时加载。模型校验包括特征/类别顺序、网络和状态转移矩阵尺寸、数值与归一化尺度。五秒外推的趋势预警需要相邻有效 RMS 持续上涨至少两秒，时间倒退或相邻特征间隔大于 1.6 秒会重新计时。冲击、饱和与姿态异常走即时规则。

在 Windows 下运行 `labview上位机/动画版/启动动画版.bat`（或 `tools/test.ps1` 重新编译后启动），左侧**“实时特征”**面板实时展示：
- **AI 状态识别（MLP+HMM）**：当前工况类别与置信度（如 `静止本底 (99%)`、`微风微振 (92%)`、`大幅舞动 (95%)`、`瞬态冲击 (90%)`）
- **AI 异常评分（马氏距离）**：相对于静止基线的异常偏离度 $s_{\text{anom}} \in [0, 1]$ 与马氏距离 $D_M$
- **5s 趋势预估（Holt）**：未来 5 秒的 $\widehat{\text{RMS}}_{t+5\text{s}}$ 预估值及趋势方向箭头（`↑` / `→` / `↓`）
- **AI 智能预警诊断**：结合当前状态与 5 秒超前预估生成的分级预警诊断信息，并联动顶部状态徽章

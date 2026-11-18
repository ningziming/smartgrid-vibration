# CSV、波形和实验记录怎么保存

## 当前记录入口

在本仓库运行“启动动画版.bat”，选择串口实时，填写“本次实验名称”，点击开始实测。停止后点击“打开实验记录”。每次会建立独立目录：

```text
labview上位机/动画版/engine/实验记录/
  时间_实验名称_唯一编号/
    telemetry.csv
    animation.csv
    serial.bin
    serial_chunks.csv
    display_settings.xml
    software_version.txt
```

- telemetry.csv：收到的波形、MCU特征和健康事件。kind区分wave/feature/health；不同类型的无关字段留空，不应当补成有效零值。
- animation.csv：最终Y/Z显示输出、限幅、活动状态与显示增益/平滑参数。它不是实际位移真值。
- serial.bin：未经文本转换的串口字节；serial_chunks.csv保存接收分块时间与偏移，二者一起保留。
- 参数与版本快照：辅助复现实验。现有software_version.txt不自动证明芯片当前烧录版本，须另外记录固件构建与板号。

这里的原始XYZ在 v1 中为抽样值，在 v2 中为十个连续原始读数的分轴均值，不是完整100Hz原始六轴。定位姿态和滤波内部问题还需要独立RTT诊断记录及参考运动数据。

## 每次实验应新增的说明

原目录外的4组历史手动标定另存于data/历史手动标定/。其目录中的1Hz、50mm不是已验真的定量输入，详见data/README.md。

在该次目录新建说明文件，至少写清：实验目的、操作者、日期、板号、坐标及安装方向、从机/主机固件提交号、供电条件、软件版本、动作开始/结束时间、参考仪器与实际输入、参数、异常和结论。

不要修改原始CSV来填结论；离线计算输出到独立analysis/子目录，记录脚本版本。已有导入记录统一标记为“历史导入、未重新验真”，即使目录名含静止或水平，也不能仅凭名字认定为有效实验。

## 上传步骤

1. 先点击停止结束记录，避免提交正在变化的CSV或不完整串口文件。
2. 保留该次完整目录，不只挑一张好看的波形图。
3. 检查目录名称、照片、CSV与备注是否含隐私；确认仍向私有仓库推送。
4. 运行tools/publish.ps1，检查列表后输入YES。
5. 在GitHub确认该次目录出现，再在另一台设备pull。

实验文件默认没有被.gitignore屏蔽。GitHub不是自动云盘；没执行commit/push的文件不会被其他设备看到。

## 查看与回放

CSV可直接在GitHub或Excel中阅读。回放使用同一次的telemetry.csv；animation.csv用于核对显示端，不是输入波形。不同历史schema、旧8字节记录和健康字段缺失情况应按解析器实际支持范围处理，不混为同一版本。

生成可复查的记录清单（Python 3.11+，只读取原始记录）：

```powershell
python tools/data-inventory.py
```

输出docs/recordings-index.json，记录文件路径、大小与SHA256。哈希用于检查文件是否变化，不证明测量正确。

## 大文件

当前导入的记录可用普通Git保存，暂未启用Git LFS，不要在只装Git的设备上误以为还要付费开大文件服务。单文件达到50MiB时先评估体积，达到100MiB时仓库检查会拒绝；不要打包成巨型ZIP强行提交。

未来长时间原始记录或视频变大时，再选择Git LFS、GitHub Release或单独的数据存储，保留仓库内的索引、SHA256及获取方法。启用LFS应在提交大文件前完成，之后克隆设备也要安装Git LFS。

官方限制说明：https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github

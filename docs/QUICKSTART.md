# 换一台电脑怎么继续

## 1. 获取仓库

在有仓库权限的GitHub账号下克隆：

```powershell
git clone https://github.com/ningziming/smartgrid-vibration.git
cd smartgrid-vibration
```

仓库内保留中文原目录和相对路径。不要只下载主机/从机子文件夹；它们共同引用根目录的SDK。建议放在较短的本地路径，不要放在只读、自动同步中或权限受限的位置。

本次建立的本地仓库位于 `C:\Users\ningz\Documents\New project\smartgrid-vibration`。原桌面工程仍保留，但它不是自动同步目录。以后需要同步的开发、动画运行和实验记录，应在这个仓库或另一台电脑的克隆目录中进行。不要两份工程轮流修改后凭日期覆盖。

## 2. 只阅读，不接硬件

GitHub网页可以直接看C/C#/Python、说明和CSV。VI、PPT等二进制材料需要下载后用对应软件查看。把整个仓库作为AI的工作目录，让AI先读根目录AGENTS.md；私有仓库需要明确给对应AI工具授权，不能仅发一个链接就假定它能访问。

## 3. 动画与离线软件自测

需要Windows、Windows PowerShell、.NET Framework 4.x（含原脚本使用的csc编译器），以及Python 3.11或更新版。C#使用系统框架库，Python工具使用标准库，无需安装额外pip包。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools/check-repository.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File tools/test.ps1
```

如果Python不在PATH里，给测试脚本传 `-Python "实际python.exe路径"`。本机的Python路径不是其他电脑的通用路径。

双击 `labview上位机/动画版/启动动画版.bat`。EXE不入库，首次启动会编译；拉取C#源码更新后，重新运行 `tools/test.ps1`，或运行engine内的重新编译脚本，避免沿用旧EXE。普通LabVIEW VI需要兼容的LabVIEW及NI-VISA环境，不能由本脚本自动转换版本。

GitHub Actions在Windows上执行路径检查、C#自测和Python工具测试；它不接设备、不验证功耗、不自动编译需要商业工具链的完整固件。本地可选C驱动/算法主机测试：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools/test.ps1 -FirmwareHostTests -Compiler "实际gcc.exe路径"
```

## 4. Keil固件

- 应用工程保存的编译器配置是ARMCC5（V5.06），不是把ARMCLANG6切过去就必然能编译。
- 设备是nRF52832_xxAA，工程引用NordicSemiconductor.nRF_DeviceFamilyPack 8.35.0；另一台设备要安装匹配或经验证兼容的设备包、J-Link驱动及下载算法。
- 本项目原有SDK依赖子集已保留，不需要重写所有Include Paths。`tools/check-repository.ps1`可检查工程中的文件引用和Include目录是否存在；它不代替编译器验证。
- 从机应用Target：IK52832_Slave；可选RTT诊断：IK52832_Slave_Diagnostic；主机应用Target：IK52832_Master。
- S132 v7.2.0。空芯片先按既有SoftDevice target下载，再编译并下载应用；已正确安装的协议栈不需要无故反复擦写。
- `固件HEX/`是导入时的历史快照，未确认与当前可靠性整改源码一致。首次迁移优先从当前源码Build，不直接把旧HEX当成新版本。

## 5. 接上当前开发板

从机MPU6050：SCL=P0.22、SDA=P0.23、3.3V、共地、AD0接地。主机TX=P0.06/RX=P0.08，使用USB-UART到电脑，115200/8N1、无流控。J-Link负责调试，不默认代替数据串口。

动画选择实际COM口和正式协议（CRC校验），一次只能有一个程序占用该串口。保持静止，观察标定/质量状态。旧8字节VI不能直接解析当前W/F/H正式帧。

本次仓库导入没有打开串口、烧录或验证板上通信；依照现行板上验收文档逐项确认，不能把CI绿灯当作硬件已通过。

## 6. 每天如何保存

开始前：关闭串口/保存编辑，确认工作区干净，再 `git pull --ff-only`。

结束后：检查修改和本次实验目录，执行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools/publish.ps1 -Message "记录本次修改或实验内容"
```

输入YES后提交全部未忽略修改并推送。遇到冲突先停止并核对双方内容，不用force或reset硬覆盖。源码与原始数据一起版本管理，不把令牌、驱动安装包、无关个人文件放进仓库。

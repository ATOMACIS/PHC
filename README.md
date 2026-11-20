# PHC — STM32F103C8 两轮自平衡车固件

基于 STM32F103C8T6 + MPU6050 的两轮自平衡车控制程序。在商家 `-V1.0` 已调好的测试版代码基础上改版：**保留原有姿态解算公式与全部极性**，去掉上电阻塞门槛，新增 K1 三态状态机、蓝牙在线调参、独立俯仰角估计与诊断输出。

> **当前状态：`v0.2.0` 稳定可用版本（2026-11-20）**
> 相对 `v0.1.0` 调试基线，**修复了平衡态自行转圈、无法原地保持的问题**，任务状态也能完成「前进 5 秒后原地保持」的完整动作，项目基础功能已完成。
> 修复针对左编码器硬件故障做了软件容错；硬件修复后的还原方法见 [CHANGELOG.md](CHANGELOG.md) 与 [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md)。

> **现场调好的参数（本版本实测可用）**：`zero=-98, dead=8, dif=1, sout=2, ski=2, slope=5`。
> 编译默认是 `zero=-115, dead=18, dif=5, sout=4, ski=2, slope=5`——**烧录后需用蓝牙重发上面这组并 `[save]`**，详见 [在线调参](#在线调参)。

## 目录

- [硬件与开发环境](#硬件与开发环境)
- [功能概览](#功能概览)
- [目录结构](#目录结构)
- [快速开始](#快速开始)
- [操作说明](#操作说明)
- [蓝牙协议](#蓝牙协议)
- [在线调参](#在线调参)
- [已知问题](#已知问题)
- [文档](#文档)
- [版权与授权](#版权与授权)

## 硬件与开发环境

| 项目 | 规格 |
|---|---|
| 主控 | STM32F103C8T6，Cortex-M3，64 KB Flash / 20 KB SRAM |
| 姿态传感器 | MPU6050，软件 I2C；陀螺 ±2000 dps，加速度 ±16 g |
| 电机驱动 | TB6612FNG 类双 H 桥，`VM` 需独立电池供电、`STBY` 拉高、必须与主控共地 |
| 电机 PWM | TIM2 `PA0`(PWMA) / `PA1`(PWMB)，20 kHz，占空比 0~100 |
| 方向引脚 | 左轮 `PB12/PB13`，右轮 `PB14/PB15`（两轮镜像接法） |
| 编码器 | 左轮 TIM3 `PA6/PA7`，右轮 TIM4 `PB6/PB7` |
| 蓝牙 | USART2 `PA2`(TX) / `PA3`(RX)，9600 8N1；JDY-31 风格 BLE 模块，透传 UUID `FFE1` |
| 指示灯 | `PC13`，低电平点亮 |
| 按键 | K1~K4，具体引脚见 `Hardware/Key.h` |
| IDE | Keil MDK-ARM 5.24.1（ARMCC），工程文件 `Project.uvprojx` |
| 烧录 | ST-Link / SWD，**请用 Keil 默认的按扇区擦除** |

> `VM` 未接时逻辑侧、PWM、PID、OLED 都正常，但电机不会转——这是最常见的「按下 K1 没反应」原因。

## 功能概览

- **K1 三态状态机**：待机 → 平衡 → 任务 → 待机，松手单击触发
- **串级 PID**：角度环 10 ms、速度环 50 ms、转向环 50 ms；倒地保护 ±50° 自动回待机
- **任务状态**：以当前速度档前进 5 秒，然后就地保持平衡；期间 PC13 每 1 秒翻转
- **平衡态原地保持**（v0.2.0 修复）：屏蔽失效的左编码器反馈，消除持续前溜与自行转圈
- **蓝牙在线调参**：`[set]` / `[get]` / `[save]`，参数存独立 FLASH 页 `0x0800F800`，无需反复烧录
- **独立俯仰角估计**：一维 Mahony / PI 互补滤波，10 Hz 通过蓝牙输出，不参与控制
- **诊断帧**：2 Hz 输出控制角、控制误差、差动量、左右轮 PWM、FLASH 校准值
- **保留**：商家传感器校准页（K4 → K2）、K2/K3 调速、蓝牙摇杆、硬件测试页

## 目录结构

```
.
├── Project.uvprojx          Keil 工程（含设备、Flash 算法、ST-Link、优化等级配置）
├── Project.uvoptx           Keil 下载器/调试配置
├── keilkill.bat             清理 Keil 中间文件
├── Start/                   CMSIS 内核层 + 启动文件
├── Library/                 STM32F10x 标准外设库
├── Hardware/                LED / OLED / Key / MPU6050 / MyI2C / Motor / PWM /
│                            Encoder / Serial / BlueSerial / NRF24L01
├── System/                  Delay / Timer / Store / MyFLASH
├── User/                    main.c / PID / DebugMode / stm32f10x_it
├── docs/                    已知问题与在线调参手册
├── .github/ISSUE_TEMPLATE/  问题反馈模板
├── .gitignore / .gitattributes
└── README.md / CHANGELOG.md / NOTICE.md
```

编译产物 `Objects/`、`Listings/`、各版本备份目录以及随车原理图 PDF 均不纳入版本管理。

## 快速开始

### 编译

用 Keil 打开 `Project.uvprojx` 直接构建，或用命令行全量重编译：

```bat
"D:\keil5\UV4\UV4.exe" -r Project.uvprojx -o Objects\build_cli.log
```

v0.2.0 编译结果：`0 Error(s), 0 Warning(s)`，`Code=30974 RO=5330 RW=364 ZI=4004`，生成 `Objects/Project.hex`（102402 B，Intel HEX，起始 `0x08000000`）。

源码编码约定：**UTF-8 无 BOM + CRLF**，由 `.gitattributes` 保证检出后仍是 CRLF。

### 烧录

用 ST-Link 烧录 `Objects/Project.hex`。**不要选择全片擦除**：

- `0x0800FC00`：商家传感器校准值 `GY_Offset` / `AngleAcc_Offset`
- `0x0800F800`：在线调参值

全片擦除会同时清空这两页，参数回退到编译默认值。Keil 默认按扇区擦除，固件映像止于 `0x08008E2B`，不触碰这两页。

## 操作说明

K1 **松手单击**（不是按下瞬间）按 `0 → 1 → 2 → 0` 循环：

| 次数 | 状态 | `RunFlag` | LED | 行为 |
|---|---|---|---|---|
| 1 | 平衡 | `1` | 常亮 | 三个 PID 环初始化，原地直立 |
| 2 | 任务 | `2` | 每 1 秒翻转 | 前进 5 秒（`S:2/0`）→ 就地保持（`S:2/1`），LED 持续翻转 |
| 3 | 待机 | `0` | 灭 | 电机停、目标与任务计时清零 |

OLED 末行 `S:<RunFlag>/<TaskPhase>` 可直接观察阶段；蓝牙同步回传 `RunFlag=%d`。
K4 单击进入调试模式（会阻塞主循环，所有蓝牙指令和诊断帧暂停），**长按 K4 退出**。

## 蓝牙协议

USART2，9600 8N1，纯 ASCII/UTF-8 文本，写入 `FFE1`，建议 `Write Without Response`。指令用半角 `[` `]` `,` 包裹，逗号后不要有空格。

### 板子 → 手机

| 帧 | 频率 | 说明 |
|---|---|---|
| `P:+012.34\r\n` | 10 Hz | 独立俯仰角（度），固定 11 字节 |
| `D:A.. P.. C.. f.. L.. R.. go.. ao..\r\n` | 2 Hz | 诊断帧；`A/P/C` 单位 0.1°，`f`=DifPWM，`L/R`=左右轮 PWM |
| `RunFlag=%d\r\n` | 事件 | 状态变化回显 `0/1/2` |
| `SpeedLevel=%d\r\n` | 事件 | 速度档变化回显 |
| `OK 名称=值` / `BAD ...` / `SAVED` / `SAVE NEED IDLE` | 事件 | 调参应答 |

> `P:` 是独立估计器，**不要用它定控制零点**；控制用的是商家陀螺主导的 `Angle`，请读 `D:` 帧的 `A`。

### 手机 → 板子

| 指令 | 作用 |
|---|---|
| `[joystick,LH,LV,RH,RV]` | `LV` → `SpeedPID.Target`，`RH` → `TurnPID.Target`；任务状态屏蔽 |
| `[key,2,up]` / `[key,3,up]` | 模拟 K2/K3，速度档 ±1 |
| `[set,名称,整数]` | 修改调参，只改 RAM 立即生效 |
| `[get]` | 查询全部调参值与 FLASH 校准值 |
| `[save]` | 掉电保存，**仅待机态允许** |

## 在线调参

| 参数 | 默认 | 范围 | 含义 |
|---|---|---|---|
| `zero` | `-115` | -500~500 | 控制零点，0.1° 单位 |
| `dead` | `18` | 0~40 | 电机死区映射起点，% 占空比 |
| `dif` | `5` | 0~30 | 转向差动 PWM 上限 |
| `sout` | `4` | 1~10 | 速度环最大前倾角，° |
| `ski` | `2` | 0~20 | 速度环 `Ki × 100` |
| `slope` | `5` | 1~20 | `AnglePID.Target` 斜率上限，0.1°/50ms |

v0.2.0 现场已调好并验证的一组值：`zero=-98, dead=8, dif=1, sout=2, ski=2, slope=5`。烧录 / 全片擦除后逐条重发这组，待机态最后 `[save]`。完整指令、诊断字段说明、调试流程和现象对照表见 [docs/TUNING.md](docs/TUNING.md)。

`[set]` 只改 RAM，**必须发 `[save]` 看到 `SAVED` 才掉电保留**。上电时 `Tune_Load() → Tune_Apply()` 会把存的值同步进 PID 结构体。

## 已知问题 / 限制

| 现象 | 状态 | 说明 |
|---|---|---|
| 平衡态自行转圈、持续前溜（v0.1.0 问题） | **Fixed in v0.2.0** | 屏蔽失效的左编码器反馈；根因与还原方法见 [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md) |
| 任务态前进时转弯（v0.1.0 问题） | **Fixed in v0.2.0** | 同上，假差速信号被消除 |
| 车无法回到出发点（只能就地停住） | 设计限制 | 缺少位置环，速度环只能把速度压回 0 |
| 左编码器故障期间转向为开环、无航向环 | 限制 | 硬件修复并把 `AveSpeed`/`DifSpeed` 改回两轮后恢复闭环 |
| 蓝牙 `[set]` 偶发无回显 | 限制 | 接收链路问题；发后看 `OK` 或 `[get]` 确认，必要时 USB-TTL 直测 PA3 |

## 文档

- [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md) — 已知问题、复现步骤、根因推导、验证实验、修复计划
- [docs/TUNING.md](docs/TUNING.md) — 在线调参完整手册
- [CHANGELOG.md](CHANGELOG.md) — 版本记录
- [NOTICE.md](NOTICE.md) — 代码来源与版权声明

## 版权与授权

本工程源自随车商家提供的测试版代码，原代码版权归原作者所有；STM32 标准外设库与 CMSIS 归各自权利人所有。本仓库**未指定开源许可证**，仅作为个人学习与调试记录，详见 [NOTICE.md](NOTICE.md)。

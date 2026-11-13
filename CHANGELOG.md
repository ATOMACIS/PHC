# 更新日志

本项目遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/) 的格式，版本号采用语义化版本。

## [0.1.0] - 2026-11-13

调试基线版本。基于商家 `-V1.0` 已测试代码改版，**刻意保留当前未解决的转圈问题**，作为后续修复的对照基线。

### 新增

- **K1 三态状态机**：松手单击 `待机(0) → 平衡(1) → 任务(2) → 待机(0)`；去掉商家原版上电时两道 K4 阻塞门槛
- **任务状态**：以当前速度档前进 5 秒后切到就地保持平衡；期间 PC13 每 1 秒翻转，与平衡态常亮区分
- **统一状态切换** `RunState_Set()`：第 3 次 K1、倒地保护、K4 调试模式三条退出路径共用，保证 PID、速度目标、任务计时与 LED 同步
- **蓝牙在线调参**：`[set]` / `[get]` / `[save]`，参数存独立 FLASH 页 `0x0800F800`（KEY `0xA55A`），不覆盖商家校准页 `0x0800FC00`
- **独立俯仰角估计**：一维 Mahony / PI 互补滤波，10 Hz 输出 `P:` 帧，不写入任何控制量
- **2 Hz 诊断帧** `D:`：输出控制角 `A`、独立俯仰角 `P`、零点平移后误差 `C`、`DifPWM`、左右轮 PWM、以及 FLASH 中的 `GY_Offset` / `AngleAcc_Offset`
- **控制修正**：控制零点平移、转向环 `Ki 1→0.1`、差动输出限幅、电机死区映射、速度环抗饱和、目标倾角斜率限制、角度环积分限幅
- **项目文档**：README、已知问题、在线调参手册、CHANGELOG、版权声明、Issue 模板、`.gitignore` / `.gitattributes`

### 修复

- 蓝牙解析前清空 `BlueSerial_StringArray` 的顺序错误（原本放在 `BlueSerial_Receive()` 之后，会抹掉刚解析的字段，导致 `joystick` / `key` / `set` / `get` / `save` 全部失配）
- `BlueSerial_Receive()` 增加字段数与长度越界保护
- `SpeedPID.OutMax` 只限制 `Out` 未限制 `IOut` 的抗饱和遗漏，改为直接等于 `sout`

### 保留不变

- 商家姿态解算公式、互补滤波参数、全部极性
- 商家传感器校准流程与 `SaveParam()` / `LoadParam()` 存储格式
- K2/K3 调速、蓝牙摇杆、调试模式硬件测试页、NRF24L01 初始化（供硬件测试页使用；2.4G 遥控主循环接收已停用）
- `CreateHexFile`、Flash 算法、ST-Link 下载配置、优化等级

### 编译产物

Keil `UV4 -r` 全量重编译：`0 Error(s), 0 Warning(s)`，`Code=30986 RO=5326 RW=364 ZI=4004`；
`Objects/Project.hex` 102418 B / 2278 行 / 36396 数据字节 / 地址范围 `0x08000000~0x08008E2B`。

### 已知问题

- 平衡状态偶尔需要原地旋转几圈才能稳定
- 任务状态前进 5 秒时无法保持直线，一侧轮子加速更快
- 缺少位置环与航向环，无法回到出发点、无法保证车头方向

详见 [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md)。

---

[0.1.0]: https://github.com/ATOMACIS/PHC/releases/tag/v0.1.0

# 系统服务、应用策略与任务接入

一次控制计算需要回答三个问题：板载设备是否完成初始化，系统观测是否足够新，本周期的指令能否送入总线。前两项由 System 层发布，应用负责选择控制量和设备安全动作；真正提交 CAN 帧的是总线任务。

## 系统服务

### Init 在调度开始前绑定板载驱动

`void System_Init(void);` 先配置 SystemView 并绑定 TIM5 微秒计时，启用 DWT 并校验保留的崩溃记录，再依次绑定串口、SPI 和 OSPI。它启动 TIM4 和 TIM5，调用 `System_IMU_Configure()` 后初始化 BMI088，随后初始化灯、蜂鸣器、按键、Flash、ADC、电源和 EricTool。只有 BMI088 报告初始化成功才启动陀螺仪 FIFO。末尾置位的 `init_finished` 表示应用回调可以进入分发；判断启动是否有故障仍需调用 `unsigned int System_Get_Init_Errors(void);`。[声明](../../User_File/System/Init/sys_init.h) · [实现](../../User_File/System/Init/sys_init.cpp)

| `Enum_System_Init_Error` 的成员 | 源码中的取值 | 读取方式 |
| --- | --- | --- |
| `SYSTEM_INIT_ERROR_NONE` | `0` | 当前没有登记这三项初始化失败。 |
| `SYSTEM_INIT_ERROR_BMI088` | `1 << 0` | 检查 BMI088 的初始化返回值及其连接。 |
| `SYSTEM_INIT_ERROR_FLASH` | `1 << 1` | 检查外部 Flash 的初始化路径。 |
| `SYSTEM_INIT_ERROR_ADC1` | `1 << 2` | 检查 ADC 启动和电压采样链路。 |

多个失败位可以同时置位，诊断代码应逐位检查。FDCAN 在内核初始化之后、线程创建之前由 `BSP_CAN_ConfigInit()` 绑定，以便使用 RTOS 对象。[启动代码](../../Core/Src/freertos.c)

### Health 发布有时间边界的整车快照

`StatusTask` 是 `Sys_Health_Init()` 和 `Sys_Health_Update()` 的调用者。它按 `SYS_HEALTH_PERIOD_MS` 的 50 ms 周期采集初始化错误、IMU、供电、Flash 和所有已注册设备，随后发布 `Struct_Sys_Health`。快照保留采样时间、状态和原因。例如，IMU 同时看样本时间与诊断发布时间，取较早者计算龄期；一批新的 SPI 恢复或丢样计数通过相邻两次采集的差异触发告警。供电必须有有效的新采样，低于默认 `SYS_HEALTH_MIN_POWER_V` 的 `18.0f` 会进入故障状态。[健康接口与阈值](../../User_File/System/Health/sys_health.h) · [采集与发布](../../User_File/System/Health/sys_health.cpp)

**任务读取。** 调用 `bool Sys_Health_GetSnapshot(Struct_Sys_Health *snapshot);` 并检查返回值。函数在短临界区内复制，再检查 ABI 版本、结构大小、首尾序号及奇偶性。`Sys_Health_Is_Safe()` 只查询健康许可。控制分支用 `SYS_Control.Is_Safe()` 读取包含导出联锁的本拍许可。发布端仅在电源为 `HEALTH_OK` 且总体为 `HEALTH_OK` 或 `HEALTH_WARN` 时置位 `Safe_To_Run`。读取端还会核对时间戳方向与 `SYS_HEALTH_STALE_TIMEOUT_US`，当前为六个健康周期，即 300 ms。调试器停住健康任务后，旧许可也会过期。

**外部调试器读取。** `SYS_HEALTH_ABI_VERSION` 当前为 6。先读 `Sequence`；若为奇数，说明写者正准备或正在复制。首值为偶数时读取结构，核对 `ABI_Version`、`ABI_Size` 和 `Sequence_End`，最后重读 `Sequence`。三个序号必须相等且为偶数，整份快照才属于同一次发布。写者先发布奇数，复制数据后先将尾序号置为偶数，最后提交首序号。在多次探针读取之间跨过更新周期时，应丢弃整个样本重读，否则设备计数和单设备状态可能来自不同批次。

**通用设备探针。** 注册入口统一为 `bool Sys_Health_Register_Device(Sys_Health_Device_Probe_t probe, void *context);`，电机、遥控器、视觉上位机、传感器与电源外设共用同一套接口。默认 `SYS_HEALTH_MAX_DEVICES` 为 48。返回失败的情形包括空回调、同一回调和上下文重复、注册槽已满。DJI、DM、QD4310 的初始化函数已经注册探针（类别 `HEALTH_DEVICE_MOTOR`）；后续 CAN 回调注册失败时会撤回探针。自有驱动与外设可沿用同一契约。实例与 `Name` 字符串必须在采集期间保持有效。探针在健康任务中填充 `Struct_Sys_Health_Device_Sample`，报告名称、类别、可选总线句柄、设备 ID、最新反馈时刻、超时阈值、自报故障以及 `Optional` 标志（默认 `false` 为安全关键设备；显式置 `true` 时，离线或故障仅使整车降级至 `HEALTH_WARN` 而不阻断 `Safe_To_Run`）。返回 false 时该实例本周期跳过；真正登记的设备若一直没有首帧，应保留有效探针并以 `Feedback_Received` 表达等待，才能在启动窗口结束后报告离线。[三类电机的接入说明](devices.md)

### 1 kHz 控制周期与系统辨识

[控制任务](../../User_File/Task/Control_Task.cpp) 只放初始化、控制和停机动作。每轮先执行一次 [`SYS_Control.Begin()`](../../User_File/System/Control/sys_control.cpp)，等待 TIM4，记录微秒时间戳，更新运动许可并推进辨识。可用 `SYS_Control.Get_Now_us()` 读取本拍时间。正常和停机分支都应走到 `SYS_Control.End()`，中间的 `continue` 会跳过本拍采样和耗时统计。

[安全服务](../../User_File/System/Health/sys_safety.cpp) 综合健康许可与导出请求，统一更新 CAN 运动门控。进入导出时立即关门，导出结束后等下一控制拍重新检查健康。关门会作废待发运动帧，设备失能、零力矩指令和控制器复位仍由应用按协议执行。

包含 [`sys_identification.h`](../../User_File/System/Control/sys_identification.h) 后，应用可以独立调用 `SYS_SysID.Start_PRBS(1.0f, 2, 5.0f)` 或 `SYS_SysID.Start_Chirp(1.0f, 2.0f, 80.0f, 5.0f, true)`。只在启动事件发生时调用一次，检查返回值。控制任务在下一拍接受配置，首拍时间为零。通过 `SYS_SysID.Get_Status()` 一次读取模式、已运行秒数、输出和运行标志，或用 `Get_Out()` 读参考值。调用 `SYS_SysID.Stop()` 可结束激励。控制任务独占步进，CLI 与应用共用启停接口，框架只记录激励参考值。

### Profile 记录任务执行时间

[`Sys_Profile_Begin()`](../../User_File/System/Profile/sys_profile.h) 直接读取 DWT 周期计数器。`Sys_Profile_End()` 以微秒向上取整，统计最近一次耗时、权重为 1/8 的指数移动平均、观测最大值（实测 WCET）和超预算次数。计时包含抢占，不含任务等待唤醒的时间，单次测量需短于计数器回绕周期。BMI088 每帧解算预算为 500 µs，控制循环每次唤醒预算为 1000 µs。八个槽位随 `SYS_Health.Profile` 发布，超预算只影响统计。

### Fault 在系统复位后保留最近一次崩溃

[异常处理](../../User_File/System/Fault/sys_fault.cpp) 使用独立的 4 KiB DTCM 栈，在 RAM_D3 起始处的 4 KiB `.noinit_crash` 保留区写入寄存器、任务名、CmBacktrace 回溯与 CRC32，清理数据缓存后按调试连接状态断点停机或复位。异常帧越界或初始化未完成时跳过回溯。解析地址应使用引发该次异常的 ELF。

启动校验通过后，`SYS_Health.Crash_Record_Pending` 指示是否待归档，`Crash_Boot_Count` 显示保留的崩溃序号，最高为 255。归档任务调用 [`Sys_Fault_Read_Pending()`](../../User_File/System/Fault/sys_fault.h) 取得副本，持久化成功后再调用 `Sys_Fault_Clear_Pending()`，保留累计序号。归档前断电可能丢失 RAM 记录。启动归档成功后，黑匣子追加崩溃标记并冻结，排查完毕可执行 `blackbox unfreeze`。

### Storage、Param 与 Blackbox

[StorageTask](../../User_File/Task/Storage_Task.cpp) 通过 FlashDB 和 FAL 管理 8 MiB W25Q64JV。[分区表](../../User_File/System/Storage/fal_cfg.h) 给 KVDB 参数、崩溃归档、TSDB 黑匣子分别分配 128、64、7936 KiB，末尾保留 64 KiB。数值参数修改立即生效，`param save` 持久化，`param reset` 恢复并保存默认值。保存、重置和清除命令先返回 `[queued]`，以随后收到的 `[OK]` 或 `[ERR]` 为准。

`eric.div_ticks` 控制遥测发送间隔，允许 1 至 1000 个传输任务循环，默认 1。`imu.calibration` 和 `imu.mount` 是二进制配置副本，数值命令不能改写，也不会在运行中重新配置 BMI088。

[Blackbox](../../User_File/System/Storage/sys_blackbox.h) 用 512 帧环形缓冲连接控制任务和存储任务。每帧 64 字节，通道 0 为母线电压。SysID 运行时置 `SYS_BLACKBOX_SYSID_ACTIVE`，通道 1 记录激励参考值。默认控制模板不把激励发送给电机。激励按 1 kHz 步进，黑匣子按 500 Hz 采样，首拍对齐激励。仅靠日志分析时应将扫频上限设在 250 Hz 以下并留出裕量，避免混叠。

#### 自定义记录通道

通道 2～10 由应用命名。下面的示例让采样端持续读取偏航角，其他模块按需发布电流。设备驱动也可通过 C 接口 `Sys_Blackbox_Set_Value(BB_CURRENT_A, current_a)` 发布数值。

```cpp
#include "sys_blackbox.h"

enum { BB_YAW_RAD = 2, BB_CURRENT_A = 3 };
static volatile float yaw_rad;

bool Init_Log()
{
    return SYS_Blackbox.Register(BB_YAW_RAD, &yaw_rad);
}

bool Publish_Log(float yaw, float current_a)
{
    yaw_rad = yaw;
    return SYS_Blackbox.Set_Value(BB_CURRENT_A, current_a);
}
```

| 接口 | 数据保留时间与冲突处理 |
| --- | --- |
| `Register(ch, &value)` | 初始化时绑定一次，每次采样读取当前值。源要自然对齐且持续有效，跨任务更新用单次标量写。已有绑定或待采值时返回 false。 |
| `Unregister(ch)` | 解除绑定后再回收变量。通道未绑定时返回 false。 |
| `Set_Value(ch, value)` | 临时值保留到下一次采样，多次写入取最新值。下一帧没有续写就清除有效位。越界、已绑定、停录、冻结或导出时返回 false。 |

只有[控制周期末尾的采样端](../../User_File/System/Storage/sys_blackbox_capture.cpp)向环形队列提交整帧。发布成功表示进入通道缓存。多个任务分别更新的变量可能来自不同时间，需同步的量请在同一个控制周期内从同一份反馈快照提取。非有限值在记录时清除对应通道有效位。CSV 中用 `channel_mask` 的第 n 位判断 `chN` 是否有效，`flags` 的第 0 位表示本拍许可，第 1 位表示辨识激励有效。应用可在停机分支之后继续发布诊断值。

#### 保留故障现场

1. 在 CDC1 或 RTT0 输入 `blackbox status`，确认 `enabled=1`、`frozen=0`，观察 `pushed` 持续增加和 `dropped` 是否增长。
2. 复现后执行 `blackbox off`，等 `flushed` 追上 `pushed` 再导出。`blackbox freeze` 会同时暂停新采样与后台写入，断电会丢失 RAM 中尚未落盘的帧。
3. 导出 `LOG_RAW.BIN` 后执行 `python3 tools/parse_blackbox.py LOG_RAW.BIN -o flight.csv`。主机弹出卷并执行 `msc off` 后，可用 `blackbox on` 恢复记录。若有崩溃冻结，先备份并排查，再执行 `blackbox unfreeze`。

### VirtualFAT 停机导出

CherryUSB 默认启用。按住 Key 上电，或在运动许可关闭后执行 `msc on`。导出期间控制任务关断运动许可并暂停采样，StorageTask 持有读锁。[只读 FAT16 卷](../../User_File/System/Storage/sys_virtual_fat.cpp) 提供 `HEALTH.TXT`、`PARAMS.TXT`、`CRASH.TXT` 与 `LOG_RAW.BIN`。复制后在主机弹出卷，再执行 `msc off`。用 [parse_blackbox.py](../../tools/parse_blackbox.py) 解析原始日志。

### CLI 命令速查

[embedded-cli 接入](../../User_File/System/CLI/sys_cli.cpp) 的缓冲位于 `.ram_d1_data`。CDC1 和 RTT 通道 0 分别组行，回车或换行提交，最多 126 个可打印 ASCII 字符。超长行整行丢弃。`help` 列出命令，`help sysid` 显示参数。ST CDC 兼容模式下通过 RTT 操作，MSC 和 WinUSB 不可用。构建参数 `-DH7_ENABLE_CLI=OFF` 同时移除 CLI 源码与 embedded-cli 库，保留 USB 设备配置、EricTool 遥测和业务层的辨识接口。

| 命令 | 参数或用途 |
| --- | --- |
| `health` | ABI v6 健康快照与全部 8 个计时槽 |
| `profile` | `show` 读取当前统计，`reset` 清零 |
| `param` | `list`、`get <key>`、`set <key> <val>`、`save`、`reset` |
| `imu` | `status` 查看姿态，`calib` 查看标定和安装矩阵 |
| `sysid` | `status`、`stop`、`prbs <amp> <div_ticks> <dur_s>`、`chirp <amp> <f0_hz> <f1_hz> <dur_s> [log]` |
| `blackbox` | `status`、`on`、`off`、`freeze`、`unfreeze`、`clear` |
| `crash` | `show` 优先显示待归档记录，`clear` 清空 Flash 归档 |
| `msc` | `status`、`on`、`off` |
| `eric` | `status`、`cdc`、`winusb`，仅切换遥测输出 |

激励幅值和时长必须为正，分别不超过 10 和 30 秒。PRBS 分频为 1 至 65535 的整数。`log` 选择对数扫频。运动许可失效或进入导出时拒绝启动，已运行的激励在控制拍停止，恢复后需重新启动。

### IMU 集中设置整机参数

`void System_IMU_Configure();` 只构造 `Struct_BMI088_VQF_Config` 并调用 `BSP_BMI088.Set_VQF_Config(config)`。当前工作树用 `0.0005f` 秒积分陀螺仪，用 `0.004f` 秒更新加速度修正。VQF 的运动零偏和静止零偏估计都已启用。调用位置在 `BSP_BMI088.Init()` 之前。[IMU 接口](../../User_File/System/IMU/sys_imu.h) · [当前整机配置](../../User_File/System/IMU/sys_imu.cpp)

更换传感器或调整整机安装方向时，可在初始化前调用 `Set_Calibration` 和 `Set_Mount_Rotation`，检查各自的布尔返回值。当前整机配置没有调用这两个方法，也没有从 Flash 恢复个体参数。默认加速度仿射阵和安装旋转均为单位阵，固定偏置为零。采用自定义安装后，应以已知方向的静止重力和绕各轴的单轴转动检验符号。[标定、坐标系与采集](devices.md) · [当前驱动声明](../../User_File/Device/Onboard/BMI088/bsp_bmi088.h)

### Callback 按外设实例分发中断

EXTI 和定时器分发先检查 `init_finished`。TIM4 的控制唤醒还检查 `ControlTaskHandle`，避免线程尚未创建就设置标志。TIM5 更新累计溢出次数。SPI2 完成回调依据当前片选端口和引脚判定是不是 BMI088 事务，再由器件状态机处理提前完成、在途和恢复；OSPI2 则有独立的轮询、收、发三个回调入口。接入新器件时应复用对应注册点，把长耗时计算移回任务上下文。[路由声明](../../User_File/System/Callback/callback.h) · [分发实现](../../User_File/System/Callback/callback.cpp)

### Timestamp 把硬件计数延伸为 64 位微秒时间

`SYS_Timestamp` 绑定 TIM5。计数器每微秒加一，`htim5.Init.Period` 为 `3600000000-1`；更新回调每小时累计一次溢出。读取时在短临界区取得溢出次数和计数，如果更新标志已经置位而中断尚未处理，就重读计数并补算一次溢出。这样在回绕点附近也能计算跨周期的龄期。C 模块可调用 `uint64_t SYS_Timestamp_Get_Microsecond(void);`，C++ 代码也可读 `SYS_Timestamp.Get_Now_Microsecond()`。移植时应同步核对时钟、预分频、自动重装值和时间戳乘数。[定时器配置](../../Core/Src/tim.c) · [时间接口](../../User_File/System/Timestamp/sys_timestamp.h) · [溢出处理](../../User_File/System/Timestamp/sys_timestamp.cpp)

### Critical 保留调用前的中断屏蔽状态

`static inline uint32_t SYS_Enter_Critical(void)` 保存 PRIMASK 并屏蔽可屏蔽中断。每条退出路径都应把同一次调用得到的值交回 `static inline void SYS_Exit_Critical(uint32_t primask)`。两侧的内存屏障保护共享数据交接顺序。嵌套调用时，内层无条件打开中断会暴露外层尚未提交的数据。将临界区限制在状态更新或有界复制，退出之后再通知 RTOS、等待总线或调用应用回调。[临界区实现](../../User_File/System/Critical/sys_critical.h)

## 两个由应用主动调用的策略

### PowerControl 用同一比例缩放一组力矩

`PowerControl` 接收同一批电机的目标力矩（N·m）、同轴角速度（rad/s）和功率上限（W），当前 `POWER_CONTROL_MAX_MOTORS` 为 4。从 `Init` 开始，每一周期依次调用 `Set_Input`、`TIM_Calculate_PeriodElapsedCallback`、`Get_Output`。计算会消费这一帧，缺少新输入或输入非法时本轮输出清零。由同一任务拥有对象，或由调用方实现同步。协议单位换算和最终发送由应用负责。[公开接口](../../User_File/Application/PowerControl/power_control.h) · [计算实现](../../User_File/Application/PowerControl/power_control.cpp)

计算先扣除保留功率。静态功耗和与转速绝对值相关的摩擦损耗构成基线；正向机械功率随共同力矩比例一次变化，铜耗随其平方变化。预测超出预算时求解限幅比例，并用同一比例乘各电机的目标力矩，维持请求的力矩分配关系。若可用预算不足以覆盖基线，比例降为零，应用可读取 `budget_below_baseline` 区分这一情形。结构体接口使用 float，实现中的功率累加和求根使用 double。

启用在线辨识后，每个时间对齐的实测功率样本最多调用一次 `Update_Identification`，传入实际力矩与速度。代码从功率中扣掉静态及机械分量，用速度绝对值之和与力矩平方和更新方向遗忘 RLS。回馈工况、非法数或缺乏有效激励会拒绝这次更新。估计超出配置上界时以最近可用系数重建；应用可用 `Get_Model_Coefficients` 查看当前系数，用 `Reset_Identification` 恢复初始值。[RLS 算法契约](algorithms.md)

### SpinMode 转换平移指令并给出相对角速度补偿

`SpinMode` 先用 `Init` 设定对齐零点和模式，再由调用方提供 `Set_theta` 的相对角及 `Set_MoveTarget` 的速度。角度用 rad，平移速度用 m/s，角速度用 rad/s。调用 `TIM_Calculate_PeriodElapsedCallback()` 后再用 `Get_Output()` 取结果。计算扣除零点，将平移指令从旋转平台坐标转换到底盘坐标；三个模式均直通角速度指令，应用负责生成该指令和限幅。[坐标与接口约定](../../User_File/Application/SpinMode/spin_mode.h) · [模式实现](../../User_File/Application/SpinMode/spin_mode.cpp)

在 `SpinMode_GIMBAL_FOLLOW` 模式，`forward` 为零；在 `SpinMode_GIMBAL_LOCK` 与 `SpinMode_CHASSIS_FOLLOW` 模式，它等于输出角速度的负值，单位仍为 rad/s。应先确认速度反馈使用的参考系，避免对同一次底盘转动重复补偿。`Set_WorldTarget` 保存供上层读取的角度，当前平移与角速度计算均不使用它。现有控制任务为应用预留了调用位置。

## 八个线程如何交接工作

`Status_Task` 每 50 ms 汇总健康快照并更新声光提示。`Control_Task` 每毫秒检查许可，通常每两拍把黑匣子帧写入 RAM。`Storage_Task` 从 RAM 取帧并批量写入 Flash，还负责参数和故障归档。CLI 由 `Transport_Task` 解析，保存参数等慢操作通过请求交给存储任务。

下表按实际强实现列出等待点。栈字节数与 CMSIS 优先级见[内存与调度](../architecture/memory_dma_rtos.md)，创建顺序见[系统总览](../architecture/overview.md)。

| 线程与实现 | 何时运行 | 当前已完成的工作与接入位置 |
| --- | --- | --- |
| [BMI088Task](../../User_File/Task/BMI088_Task.cpp) | 无限等待掩码 `0x0003` 中任一线程标志。 | 续传位触发 SPI 服务，有待处理样本时循环解算直到队列为空，再发布健康诊断和姿态遥测。 |
| [ControlTask](../../User_File/Task/Control_Task.cpp) | TIM4 按 1 kHz 设置 `0x0001`，任务阻塞等标志。 | [`SYS_Control`](../../User_File/System/Control/sys_control.h) 管理本拍许可、采样和计时。业务控制和针对具体驱动的失能动作留给应用。 |
| [CanTxTask](../../User_File/Task/Can_Tx_Task.cpp) | 提交事件唤醒；一个内核节拍超时后也会重试。 | 处理总线恢复，分别发送异步与周期帧。设备 API 返回请求入队状态，执行结果以反馈帧为准。 |
| [TransportTask](../../User_File/Task/Transport_Task.cpp) | 各次发送尝试之间用 `osDelay(1)` 让出一个节拍。 | [`SYS_Transport`](../../User_File/System/Transport/sys_transport.cpp) 启动所选 USB 后端并绑定 BMI088 的 yaw、pitch、roll。处理 CDC1 与 RTT 命令，按分频值发送遥测。 |
| [TIM_1ms_Task](../../User_File/Task/TIM_1ms_Task.cpp) | 按绝对节拍调用 `osDelayUntil`。 | 板载与应用回调共用任务文件顶部的 `TIM_1ms_Callback_Table`，可直接调整每项周期和顺序。 |
| [StatusTask](../../User_File/Task/Status_Task.cpp) | 换算 50 ms 截止时间并调用 `osDelayUntil`；晚点会重新安排下一次期限。 | [`SYS_Status`](../../User_File/System/Health/sys_status.cpp) 更新健康快照和声光提示。静音只作用于声音。 |
| [InsTask](../../User_File/Task/Ins_Task.cpp) | 无限等待应用线程标志 `0x0001`。 | 当前只留有惯导扩展入口，调度器中的姿态解算由 BMI088Task 承担。 |
| [StorageTask](../../User_File/Task/Storage_Task.cpp) | 正常空闲时休眠 5 个节拍，导出期间每轮休眠 1 个节拍。 | [存储服务](../../User_File/System/Storage/sys_storage_service.cpp) 处理挂载、参数请求和黑匣子刷写。复合模式下还负责 MSC 轮询和整个导出会话的读锁。 |

### 自定义毫秒回调

直接编辑 [TIM_1ms_Task.cpp](../../User_File/Task/TIM_1ms_Task.cpp) 中的 `TIM_1ms_Callback_Table`。每一行包含周期（毫秒）和无参数、无返回值的回调。先声明或定义函数，再把 `{5, User_5ms_Callback},` 加入表中。默认从第 0 拍开始执行，同拍按表序调用。周期为 0 或回调为空时跳过对应行，表中其他行照常执行。

| 默认周期 | 板载维护 |
| --- | --- |
| 1 ms | W25Q64JV 自动轮询超时、按键边沿处理、BMI088 传输维护、UART 接收恢复 |
| 10 ms | WS2812 刷新、ADC 采样 |
| 50 ms | 按键电平采样 |
| 128 ms | BMI088 温度读取与加热 PID |

整个表在低优先级任务中执行。回调应短且不阻塞。若调整温控周期，同步检查[加热 PID 的 0.128 秒步长](../../User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel.cpp)。停用 ADC 会影响电源状态更新。TIM4 唤醒的主控制任务有独立的 1 kHz 节拍。

[绝对周期等待](../../User_File/System/Timestamp/sys_period.h) 由毫秒任务和状态任务复用。需要周期融合时，惯导任务也可用 `Class_Sys_Period` 在初始化时设置间隔，每次循环调用 `Wait()`。

在控制任务里，仅凭存留的 CAN 周期槽或上一次健康快照继续运行，会让设备在状态变化后收到过期目标。应用应先检查本周期许可，再发布新目标；失去许可时关闭运动门控、清理待发指令，并采用驱动可实际提交的安全动作。台架接入示例见[构建与移植指南](../guides/getting_started_and_porting.md)。

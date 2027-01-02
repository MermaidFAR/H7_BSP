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

[控制任务](../../User_File/Task/Control_Task.cpp) 只放初始化、控制和停机动作。每轮先执行一次 [`SYS_Control.Begin()`](../../User_File/System/Control/sys_control.cpp)，等待 TIM4，记录微秒时间戳，更新运动许可并推进辨识。`SYS_Control.Get_Cycle_Start_us()` 返回任务唤醒时记录的本轮起始时间，整轮保持不变。需要调用时刻的实时读数时，使用 `SYS_Timestamp.Get_Now_Microsecond()`。正常和停机分支都应走到 `SYS_Control.End()`，中间的 `continue` 会跳过本拍采样和耗时统计。

[安全服务](../../User_File/System/Health/sys_safety.cpp) 综合健康许可与导出请求，统一更新 CAN 运动门控。进入导出时立即关门，导出结束后等下一控制拍重新检查健康。关门会作废待发运动帧，设备失能、零力矩指令和控制器复位仍由应用按协议执行。

包含 [`sys_identification.h`](../../User_File/System/Control/sys_identification.h) 后，应用可以独立调用 `SYS_SysID.Start_PRBS(1.0f, 2, 5.0f)` 或 `SYS_SysID.Start_Chirp(1.0f, 2.0f, 80.0f, 5.0f, true)`。只在启动事件发生时调用一次，检查返回值。控制任务在下一拍接受配置，首拍时间为零。通过 `SYS_SysID.Get_Status()` 一次读取模式、已运行秒数、输出和运行标志，或用 `Get_Out()` 读参考值。调用 `SYS_SysID.Stop()` 可结束激励。控制任务独占步进，CLI 与应用共用启停接口，框架只记录激励参考值。

### Profile 记录任务执行时间

[`Sys_Profile_Begin()`](../../User_File/System/Profile/sys_profile.h) 直接读取 DWT 周期计数器。`Sys_Profile_End()` 以微秒向上取整，统计最近一次耗时、权重为 1/8 的指数移动平均、观测最大值（实测 WCET）和超预算次数。计时包含抢占，不含任务等待唤醒的时间，单次测量需短于计数器回绕周期。BMI088 每帧解算预算为 500 µs，控制循环每次唤醒预算为 1000 µs。八个槽位随 `SYS_Health.Profile` 发布，超预算只影响统计。

### Fault 在系统复位后保留最近一次崩溃

[异常处理](../../User_File/System/Fault/sys_fault.cpp) 使用独立的 4 KiB DTCM 栈，在 RAM_D3 起始处的 4 KiB `.noinit_crash` 保留区写入寄存器、任务名、CmBacktrace 回溯与 CRC32，清理数据缓存后按调试连接状态断点停机或复位。异常帧越界或初始化未完成时跳过回溯。解析地址应使用引发该次异常的 ELF。

启动校验通过后，`SYS_Health.Crash_Record_Pending` 指示是否待归档，`Crash_Boot_Count` 显示保留的崩溃序号，最高为 255。归档任务调用 [`Sys_Fault_Read_Pending()`](../../User_File/System/Fault/sys_fault.h) 取得副本，持久化成功后再调用 `Sys_Fault_Clear_Pending()`，保留累计序号。归档前断电可能丢失 RAM 记录。检测到待归档崩溃时，本次启动转入手动记录模式，保留上一轮波形。通过 `crash show` 查看最近的异常，准备就绪后用 `blackbox start` 开启新一轮记录。

### Storage、Param 与 Blackbox

[StorageTask](../../User_File/Task/Storage_Task.cpp) 统一访问 W25Q64JV。[分区表](../../User_File/System/Storage/fal_cfg.h) 保留原址的 128 KiB 参数区和 64 KiB 崩溃区。两份波形各 3328 KiB，共享 1024 KiB 快照区。两个事件区各 152 KiB，运行目录与启动事件各 8 KiB。完整格式见 [BB02 变长帧与快照](../architecture/blackbox_bb02.md)。

**升级行为。** 直接使用新分区，主电源稳定后自动开始，或由应用显式开始。初次启用 A、B 区时分别回收对应区域的旧波形，事件和快照按需复用各自空间。旧日志可能被覆盖，如需留存请在升级前导出。按住 Key 上电仍只导出，待机期间不推进运行编号，参数与 Crash 区地址保持不变。

**运行边界。** 默认自动模式要求健康系统报告主电源正常且电压达到 `SYS_HEALTH_MIN_POWER_V`（默认 18 V），连续稳定至少 250 ms。建库后再次核对才切区。仅插 USB 时只要主电压未达条件就保持待机。若台架同时接主电，按住 Key 启动导出或在初始化时选择 `SYS_Blackbox.Set_Mode(BLACKBOX_MANUAL)`。业务准备好后调用 `SYS_Blackbox.Start_Run()` 或输入 `blackbox start`。显式开始可以在未接主电时使用，不会授予运动许可。请求成功只说明已受理，等待 `blackbox status` 的 `active=1`。首次扫描空白芯片和建立时间序列库可能耗时，之前的异常存入启动区。

同一轮上电最多开始一次运行。重复调用、掉线恢复、暂停和 USB 插拔沿用同一个运行编号。下次重新上电满足自动条件会再切换一次。只保留最近两轮的目录，第三轮会复用最早的区。`blackbox off` 停止新增并允许后台排空，`on` 恢复采集开关。`freeze` 同时暂停刷写，`unfreeze` 解除本次手动冻结。`blackbox clear` 仅在活动运行且没有正在写入的快照时清除当前波形区，保留另一轮和独立快照。擦除耗时，建议停机操作。

参数修改立即生效，`param save` 持久化，`param reset` 恢复并保存默认值。`eric.div_ticks` 控制遥测发送间隔，允许 1 至 1000 个传输任务循环，默认 1。`imu.calibration` 和 `imu.mount` 是二进制配置副本，数值命令不能改写。

#### 自定义记录通道

在 [Control_Task](../../User_File/Task/Control_Task.cpp) 初始化段注册长期有效、自然对齐的静态变量。默认 500 Hz，运行开始前可配置全局频率及各通道频率。全局频率需整除 1000，各通道频率需整除全局频率，0 表示继承全局。支持 `bool`、8/16/32 位定宽有符号和无符号整数、`float`。名称最长 15 字节，单位最长 7 字节。运行描述固定后只能重新绑定相同配置，先 `Unregister(ch)` 再释放原变量。

```cpp
#include "sys_blackbox.h"
#include "sys_event.h"

static float speed_rpm;
static int16_t current_ma;
static bool motor_online;

bool Init_Log()
{
    return SYS_Blackbox.Set_Sample_Rate(500) &&
           SYS_Blackbox.Register(2, &speed_rpm, 0, "speed", "rpm") &&
           SYS_Blackbox.Register(3, &current_ma, 0, "current", "mA") &&
           SYS_Blackbox.Register(4, &motor_online, 50, "online") &&
           SYS_Blackbox.Set_Snapshot_Window(5000, 1000);
}

bool Publish_Log(float error)
{
    return SYS_Blackbox.Set_Value(5, error);
}
```

CH0 采母线电压，全局频率可整除 20 Hz 时按 20 Hz 读取。CH1 记录系统辨识激励，首拍与激励对齐。用户使用 CH2～15。`Set_Value` 或 C 接口 `Sys_Blackbox_Set_Value` 向未绑定的 float 通道发布一次数值，下次到期取最后一次发布。待机、停录、导出或已绑定时返回 false。非有限值和本拍缺失值在 BB02 CSV 中留空。`channel_mask` 第 n 位表示通道 n 有效。`flags` 低两位分别为本拍运动许可和辨识激励有效。分析扫频时应按实际采样率选择信号带宽，留出防混叠余量。

### 事件记录与重启后排查

[StatusTask](../../User_File/System/Storage/sys_event_health.cpp) 每 50 ms 观察一次板载设备、外部设备、故障原因和运行许可变化。故障持续时不重复入队，恢复时记一条。短于巡检周期的异常可在检测处主动记录。用户事件直接写短文字，长度上限 32 个 UTF-8 字节，可附带一个有符号 32 位整数。空文本、超长、控制字符或队列无空间时返回 false。调用时复制文本，不执行格式化。

```cpp
#include "sys_event.h"
#include "sys_blackbox.h"

void Motor_Stalled(int32_t motor_id)
{
    SYS_Event.Error("电机堵转", motor_id);
    SYS_Blackbox.Trigger("motor stall");
}
```

同样可调用 `SYS_Event.Info("ready")`、`SYS_Event.Warn("CAN timeout", 2)`。旧的 `SYS_Event.Record(code, argument)` 与 C 接口 `Sys_Event_Record` 保持可用。只在状态变化时调用，返回 true 表示进入 RAM 队列。默认队列 64 条，普通 Info 预留末 8 个位置给更重要的事件。StorageTask 每轮最多写 4 条并回读验证。

- `event fault` 查询最近一次板载、外设故障或用户 Error，`event last` 查最新一条，`event list 2` 按新到旧查看第 2 页。待机默认查询最近有效运行，尚无运行时查询启动区。`health` 反映本次上电的实时状态。
- `event fault previous` 查询上一轮。待机时该轮就是最近一次运行。`event list startup` 查看启动区，包含建库前和仅接 USB 期间的事件。启动区编号为 0，在多次上电间连续追加。
- 每个运行事件区最多 2432 条，启动区最多 128 条。写满后回收最旧的 64 条。`remaining` 是容量减去有效记录数，0 时仍可继续轮换。`saved`、`invalid`、`pending`、`dropped` 分别表示有效、损坏、待写和拒绝或写入失败数量。`event clear` 只清当前活动运行，尚无任何运行时可清启动区。

#### 故障快照

- 运动健康许可由允许转为禁止时自动请求 `HEALTH_STOP` 快照。启动等待、辅助告警和单独的文字消息不会触发。也可用 `SYS_Blackbox.Trigger("reason")` 或 `snapshot trigger test`。上一次尚未结束或间隔不足一秒时拒绝重复请求。
- 默认故障前 5 秒、后 1 秒。窗口接口以毫秒计，前后各不超过 10000 ms，总和 1～12000 ms。后台按完整波形块复制，连续录波继续。快照按实际字节数占用整扇区，空间不足时回收最早快照。`snapshot list` 查看编号、运行、原因和长度。`partial=1` 提示窗口不足、缺帧或写入中断。无已提交数据的条目只保留触发信息。
- 512 帧队列按约 40 ms 或块满提交，突发断电仍可能丢掉 RAM 和未提交块。存储繁忙会延长窗口。通过 `blackbox status` 查看 `dropped` 和 `high`。备份前等待 `snapshot_busy=0`，停机后可用 `blackbox off` 等到 `pushed=flushed` 且 `event status` 的 `pending=0`。

### VirtualFAT 停机导出

按住板载 Key 上电，或在运动许可关闭后执行 `msc on`。导出暂停采样，存储任务独占读锁。复制后先在主机弹出卷，再用 `msc off` 释放，单独拔线不会恢复写入。新布局导出 `HEALTH.TXT`、`PARAMS.TXT`、`CRASH.TXT`、`RUNS.TXT` 和以下 6 个二进制文件。`RUNS.TXT` 标明最近运行、所在区和上一轮编号。原始分区可能残留已复用运行的部分块，解析时使用目录或明确指定运行编号。

```bash
python3 tools/parse_blackbox.py WAVE_A.BIN --meta RUN_META.BIN -o a.csv
python3 tools/parse_blackbox.py WAVE_B.BIN --meta RUN_META.BIN -o b.csv
python3 tools/parse_events.py EVENTS.BIN --run 1 -o events.csv
python3 tools/parse_events.py STARTUP.BIN -o startup.csv
python3 tools/parse_blackbox.py SNAPSHOT.BIN --list-snapshots
python3 tools/parse_blackbox.py SNAPSHOT.BIN --snapshot 1 -o snapshot.csv
```

将示例中的 1 换成实际运行或快照编号。旧版 `LOG_RAW.BIN` 可用 `python3 tools/parse_blackbox.py LOG_RAW.BIN -o old.csv` 解析。[波形工具](../../tools/parse_blackbox.py) 识别 BB01、BB02 和 SNP2，[事件工具](../../tools/parse_events.py) 识别 EV01 和 EV02。

### CLI 命令速查

[embedded-cli 接入](../../User_File/System/CLI/sys_cli.cpp) 的缓冲位于 `.ram_d1_data`。CDC1 和 RTT 通道 0 分别组行，回车或换行提交，最多 126 个可打印 ASCII 字符。超长行整行丢弃。`help` 列出命令，`help sysid` 显示参数。ST CDC 兼容模式下通过 RTT 操作，MSC 和 WinUSB 不可用。构建参数 `-DH7_ENABLE_CLI=OFF` 同时移除 CLI 源码与 embedded-cli 库，保留 USB 设备配置、EricTool 遥测和业务层的辨识接口。

| 命令 | 参数或用途 |
| --- | --- |
| `health` | ABI v6 健康快照与全部 8 个计时槽 |
| `profile` | `show` 读取当前统计，`reset` 清零 |
| `param` | `list`、`get <key>`、`set <key> <val>`、`save`、`reset` |
| `imu` | `status` 查看姿态，`calib` 查看标定和安装矩阵 |
| `sysid` | `status`、`stop`、`prbs <amp> <div_ticks> <dur_s>`、`chirp <amp> <f0_hz> <f1_hz> <dur_s> [log]` |
| `blackbox` | `status`、`start`、`on`、`off`、`freeze`、`unfreeze`、`clear` |
| `snapshot` | `list [页码]`、`trigger [原因]` |
| `event` | `status`、`fault`、`last`、`list` 后可加 `previous` 或 `startup`，`list` 末尾可加页码。分页与 `clear` 为异步请求。 |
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

`Status_Task` 每 50 ms 汇总健康快照、观测事件与运行许可边沿并更新声光提示。`Control_Task` 每毫秒检查许可，默认每两拍把黑匣子样本写入 RAM。`Storage_Task` 管理 A/B 运行目录切换，从 RAM 取样编码 BB02 块、落盘 EV02 事件与独立故障快照，并负责参数和崩溃归档。CLI 由 `Transport_Task` 解析，保存参数、分页读事件等慢操作通过异步请求交给存储任务。

下表按实际强实现列出等待点。栈字节数与 CMSIS 优先级见[内存与调度](../architecture/memory_dma_rtos.md)，创建顺序见[系统总览](../architecture/overview.md)。

| 线程与实现 | 何时运行 | 当前已完成的工作与接入位置 |
| --- | --- | --- |
| [BMI088Task](../../User_File/Task/BMI088_Task.cpp) | 无限等待掩码 `0x0003` 中任一线程标志。 | 续传位触发 SPI 服务，有待处理样本时循环解算直到队列为空，再发布健康诊断和姿态遥测。 |
| [ControlTask](../../User_File/Task/Control_Task.cpp) | TIM4 按 1 kHz 设置 `0x0001`，任务阻塞等标志。 | [`SYS_Control`](../../User_File/System/Control/sys_control.h) 管理本拍许可、采样和计时。业务控制和针对具体驱动的失能动作留给应用。 |
| [CanTxTask](../../User_File/Task/Can_Tx_Task.cpp) | 提交事件唤醒；一个内核节拍超时后也会重试。 | 处理总线恢复，分别发送异步与周期帧。设备 API 返回请求入队状态，执行结果以反馈帧为准。 |
| [TransportTask](../../User_File/Task/Transport_Task.cpp) | 各次发送尝试之间用 `osDelay(1)` 让出一个节拍。 | [`SYS_Transport`](../../User_File/System/Transport/sys_transport.cpp) 启动所选 USB 后端并绑定 BMI088 的 yaw、pitch、roll。处理 CDC1 与 RTT 命令，按分频值发送遥测。 |
| [TIM_1ms_Task](../../User_File/Task/TIM_1ms_Task.cpp) | 按绝对节拍调用 `osDelayUntil`。 | 板载与应用回调共用任务文件顶部的 `TIM_1ms_Callback_Table`，可直接调整每项周期和顺序。 |
| [StatusTask](../../User_File/Task/Status_Task.cpp) | 换算 50 ms 截止时间并调用 `osDelayUntil`；晚点会重新安排下一次期限。 | [`SYS_Status`](../../User_File/System/Health/sys_status.cpp) 更新健康快照、观测故障事件与快照触发边沿，并驱动声光提示。静音只作用于声音。 |
| [InsTask](../../User_File/Task/Ins_Task.cpp) | 无限等待应用线程标志 `0x0001`。 | 当前只留有惯导扩展入口，调度器中的姿态解算由 BMI088Task 承担。 |
| [StorageTask](../../User_File/Task/Storage_Task.cpp) | 正常空闲时休眠 5 个节拍，导出期间每轮休眠 1 个节拍。 | [存储服务](../../User_File/System/Storage/sys_storage_service.cpp) 处理挂载、参数、运行目录、EV02 事件、BB02 波形与独立快照刷写。复合模式下还负责 MSC 轮询和整个导出会话的读锁。 |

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

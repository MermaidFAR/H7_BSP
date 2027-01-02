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
- 默认故障前 5 秒、后 1 秒。窗口接口以毫秒计，前后各不超过 10000 ms，总和 1～12000 ms。后台按完整波形块复制，连续录波继续。快照按实际字节数占用整扇区，空间不足时回收最早快照。`snapshot list` 查看编号、运行、原因和长度。`Window` 列为 `full` 表示窗口完整，`partial` 提示窗口不足、缺帧或写入中断。无已提交数据的条目只保留触发信息。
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

### 在本机演示 CLI

没有开发板也可以在 Linux 终端体验命令行。用本机的 C/C++ 编译器、CMake 和 Ninja，在仓库根目录运行下面三行。编译完成后，再次打开只需最后一行。

```bash
cmake -S Tests/CLI -B build/CLI -G Ninja
cmake --build build/CLI
./build/CLI/cli_test demo
```

[本机演示](../../Tests/CLI/cli_test.cpp) 注入两台模拟电机的健康状态，用内存模拟片外 Flash。第一轮运行时，`0x202` 离线 200 ms 后恢复。程序重新挂载这片 Flash，开启第二轮运行，自动执行前三条查询。看到 `CAT_BSP>` 后，可以继续输入命令。

| 输入 | 在本例中看什么 |
| --- | --- |
| `event list previous` | 按时间从新到旧看四条记录。顺着编号从 1 读到 4，可见掉线、撤销许可、恢复、重新放行。 |
| `event fault previous` | 查看 `LAST FAULT`。上次运行第 6.060 秒，`0x202` 的反馈超时，状态从 `OK` 变为 `OFFLINE`。 |
| `snapshot list` | 同一时刻触发了 `HEALTH_STOP` 快照，`Window` 为 `full` 表示采样窗口完整。 |
| `motor list` | 当前两台电机都是 `OK`。模拟设备没有物理总线，`Bus` 显示 `-`。 |
| `blackbox status` | `run=2 bank=B older=1`，当前正在写 B 区，上一轮记录仍在 A 区。 |

输入 `help` 查看命令，输入 `exit` 或按 Ctrl+C 退出演示。演示运行固件的命令解析、事件记录、波形采样和存储代码。等待输入时模拟时钟暂停，退出后数据清空。硬件时序、总线收发与断电恢复需在实板验证。

#### 跟着一次掉线读快照

**第一步，在 `CAT_BSP>` 输入 `event list previous`。** `[queued]` 表示请求已排队，`[OK]` 表示读取成功。看 `EVENT LOG` 中 `Run #1` 的事件。`V` 列是事件发生时的母线电压，`-` 表示该条记录未携带电压。第 1 条 `OK -> OFFLINE (STALE)` 表示反馈超时。第 3 条 `OFFLINE -> OK (was STALE)` 表示已恢复，括号里保留上次故障的原因。两条记录相隔 200 ms。许可恢复后，实际运动仍取决于控制程序和驱动反馈。

```text
  ┌─────────────────────────────── EVENT LOG ────────────────────────────────┐
  │  Run #1   /   Page 1   /   Count 4   /   Newest first                    │
  ├──────┬──────────────┬───────┬────────────────┬───────────────────────────┤
  │    # │     Time (s) │   V   │ Source         │ Event                     │
  ├──────┼──────────────┼───────┼────────────────┼───────────────────────────┤
  │    4 │     6.260000 │ 24.50 │ SYSTEM         │ HEALTH_ALLOWED            │
  │    3 │     6.260000 │ 24.50 │ DJI 0x202      │ OFFLINE -> OK (was STALE) │
  │    2 │     6.060000 │ 24.50 │ SYSTEM         │ HEALTH_STOP               │
  │    1 │     6.060000 │ 24.50 │ DJI 0x202      │ OK -> OFFLINE (STALE)     │
  └──────┴──────────────┴───────┴────────────────┴───────────────────────────┘
```

**第二步，输入 `event fault previous` 查看最近一次故障。** 详情使用本次上电以来的时分秒，时间带 3 位或 6 位小数。事件编号和快照编号各自计数。

```text
CAT_BSP> event fault previous

  ┌──────────── LAST FAULT ────────────┐
  │                                    │
  │  Run          #1                   │
  │  Event        #1                   │
  │  Time         00:00:06.060         │
  │  Device       DJI Motor            │
  │  Bus          -                    │
  │  ID           0x202                │
  │  State        OK -> OFFLINE        │
  │  Reason       Feedback Timeout     │
  │  Mask         0x00000002           │
  │  Voltage      24.50 V              │
  │  Snapshot     #1                   │
  │                                    │
  └────────────────────────────────────┘
```

`Snapshot` 显示同一轮、同一微秒触发的 `HEALTH_STOP` 快照编号。若标记为 `(partial)`，可用 `snapshot list` 查看已提交字节数。显示 `-` 表示当前目录中没有匹配记录。快照仍在写入时，等 `blackbox status` 的 `snapshot_busy=0` 后再查。CLI 显示目录，原始波形保存在 `SNAPSHOT.BIN` 中。

```text
CAT_BSP> snapshot list

  ┌───────┬───────┬─ SNAPSHOTS ──┬──────────┬─────────┬──────────────────────┐
  │    ID │   Run │     Time (s) │    Bytes │ Window  │ Trigger              │
  ├───────┼───────┼──────────────┼──────────┼─────────┼──────────────────────┤
  │     1 │     1 │     6.060000 │    30092 │ full    │ HEALTH_STOP          │
  └───────┴───────┴──────────────┴──────────┴─────────┴──────────────────────┘
```

**第三步，回到 Linux 终端。** 在仓库根目录运行以下命令。第一行重新运行固定演示并把模拟快照分区保存到新文件，已有同名文件会保留。查看实板数据时跳过第一行，改用[停机导出](#virtualfat-停机导出)获得的文件。

```bash
./build/CLI/cli_test demo_export build/CLI/SNAPSHOT.BIN
python3 tools/parse_blackbox.py build/CLI/SNAPSHOT.BIN --list-snapshots
python3 tools/parse_blackbox.py build/CLI/SNAPSHOT.BIN --snapshot 1 -o build/CLI/snapshot.csv
less -S build/CLI/snapshot.csv
```

**第四步，核对采样值。** 在 `less` 中输入 `/6061000` 并按回车。该行时间为 6.061 秒，紧接着 6.060 秒的故障事件。再搜 `/6261000` 查看恢复。按 `q` 退出。下表节选实际采样行。

| `timestamp_us` | `flags` 的最低位 | CH0 电压 | 读法 |
| --- | --- | --- | --- |
| 6059000 | 1 | 空 | 故障前最后一帧，允许运动 |
| 6061000 | 0 | 24.5 V | 故障后的第一帧，运动许可已撤销 |
| 6259000 | 0 | 空 | 恢复前最后一帧，仍禁止运动 |
| 6261000 | 1 | 24.5 V | 恢复后的第一帧，重新放行 |

本例按 500 Hz 录波，电压按 20 Hz 采样。空格表示该拍没有相应的通道值。快照保存已录制的波形，设备健康注册只提供状态和故障原因。若还要看转速或电流，先把它们绑定到 CH2～15 再运行。历史快照无法补录这些数据。

### 用 USB 终端查电机与故障

1. 接入支持数据传输的 USB 线。默认 CherryUSB 提供 CDC0（EricTool）与 CDC1（CLI）。选择名为 `CLI` 的接口，串口号由主机分配。若只显示两个普通串口，分别发送 `help` 确认。
2. 用终端打开 CDC1，选择 UTF-8 文本、等宽字体和至少 80 列，关闭本地回显。回车用 CR、LF 或 CRLF。可选 115200、8N1、无流控，虚拟串口不会按此波特率限速。已安装 pyserial 时，Linux 用 `python3 -m serial.tools.list_ports -v` 列出设备，再用 `python3 -m serial.tools.miniterm /dev/ttyACM1 115200` 连接。Windows 可用 `python -m serial.tools.miniterm COM8 115200`。端口名按实际设备替换。按 Ctrl+] 退出 miniterm。
3. 直接键入命令并回车。下面是一次典型排查的示例。`CAT_BSP> ` 是提示符，输入命令时省略它。

```text
CAT_BSP> motor list

  ┌────┬──────────┬───────┬────────┬─ MOTORS ─┬─────┬────────┬───────────────┐
  │  # │ Driver   │ Bus   │ ID     │ State    │ En  │ Age ms │ Reason        │
  ├────┼──────────┼───────┼────────┼──────────┼─────┼────────┼───────────────┤
  │  1 │ DJI      │ CAN1  │ 0x201  │ OK       │ on  │      2 │ -             │
  │  2 │ DJI      │ CAN1  │ 0x202  │ OFFLINE  │ on  │     51 │ STALE (0x2)   │
  ├────┴──────────┴───────┴────────┴──────────┴─────┴────────┴───────────────┤
  │  Motors 2  /  Page 1/1                                                   │
  └──────────────────────────────────────────────────────────────────────────┘

CAT_BSP> health
CAT_BSP> event fault previous
CAT_BSP> snapshot list
```

`motor list` 每页显示最多 8 台电机，`motor list 2` 翻页。每次命令读取一份健康快照并筛选电机。`En` 是设备驱动上报的使能位，`health` 的 `Motion` 是综合运动许可。`Age ms` 为该次健康巡检时的反馈龄期，`-` 表示尚无有效时间。空列表时先确认电机已经初始化并完成健康巡检。查询不发送 CAN 控制指令。

查看参数用 `param list` 和 `param get eric.div_ticks`。例如 `param set eric.div_ticks 5` 将遥测间隔改成 5 个传输任务循环，立即生效。想保留到下次上电时再执行 `param save` 并等待 `[OK]`。导出前先停机，确认运动许可关闭，输入 `msc on`，复制文件并弹出卷，最后执行 `msc off`。详细文件和命令见上方导出章节。

### CLI 命令速查

`help`、电机、健康、性能、IMU、黑匣子状态、事件和快照使用无颜色的 UTF-8 边框，表格最宽 78 列。快照、电机、事件、性能和 IMU 表格每个字段单独一列。长字段在原栏内续行，电压在事件列表和详情中均保留两位小数。使用中文字体时将框线设为单格宽。参数表保留 `key=value`，崩溃文本原样输出。脚本如按旧字段抓取 CLI 文本，需要同步调整。二进制日志和 CSV 的格式保持不变。

[CLI 实现](../../User_File/System/CLI/sys_cli.cpp) 在 CDC1 和 RTT 各自的行缓冲中调用 embedded-cli 原位分词，帮助和执行共用一张只读命令表。带参数时须写全命令名。无参数的单个单词可按唯一前缀补全，存在多个候选时只显示候选。缓冲位于 `.ram_d1_data`。回车或换行提交，最多 126 个可打印 ASCII 字符。超长行整行丢弃。`help` 列出命令，`help sysid` 显示参数。ST CDC 兼容模式下通过 RTT 操作，MSC 和 WinUSB 不可用。构建参数 `-DH7_ENABLE_CLI=OFF` 同时移除 CLI 源码与 embedded-cli 库，保留 USB 设备配置、EricTool 遥测和业务层的辨识接口。

| 命令 | 参数或用途 |
| --- | --- |
| `health` | ABI v6 健康快照与全部 8 个计时槽 |
| `motor` | `list [页码]` 查电机名称、总线、ID、健康状态、使能、反馈龄期和原因位 |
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

### Timestamp 统一使用 64 位整数微秒

| 使用场景 | 推荐入口 | 时间含义 |
| --- | --- | --- |
| C 或 C++ 中获取此刻、标记反馈、计算超时 | `SYS_Timestamp_Get_Microsecond()` | 调用时读取 TIM5，返回 `uint64_t` 微秒 |
| 控制目标、采样或本拍内多处需要同一时间 | `SYS_Control.Get_Cycle_Start_us()` | `Begin()` 唤醒后锁定的本拍起点，直到下一拍保持不变 |
| 分析某段代码耗时 | `Sys_Profile_Begin()` 和 `Sys_Profile_End()` | 由现有 Profile 槽汇总，包含抢占时间 |

`sys_timestamp.h` 可直接由 C 或 C++ 包含。判断超时先计算整数差值，需要秒数时再换算。不要先把长时间运行的两个绝对时间截成 `float` 再做相减。来自外部设备的时间戳还需要确认同一时基，未来时间戳应单独处理。

```cpp
#include "sys_timestamp.h"

bool Feedback_Expired(uint64_t last_us, uint64_t timeout_us)
{
    const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
    return now_us < last_us || now_us - last_us > timeout_us;
}
```

`SYS_Timestamp.Get_Current_Timestamp()` 和 `SYS_Timestamp.Get_Now_Microsecond()` 仍兼容旧 C++ 工程，前者转发到后者。两者使用同一个计数逻辑。浮点秒、毫秒换算供显示，`Class_Time` 表示可带符号的时长。新业务统一使用上表入口。

`System_Init` 绑定并启动 TIM5。计数器每微秒加一，`ARR = 3600000000 - 1`，每小时触发更新。读取期间若硬件已置位更新标志而中断尚未处理，代码重读计数并补计一次回绕。读溢出次数、读 CNT、检查更新标志及必要的重读必须留在同一临界区。[定时器配置](../../Core/Src/tim.c) · [接口](../../User_File/System/Timestamp/sys_timestamp.h) · [回绕实现](../../User_File/System/Timestamp/sys_timestamp.cpp) · [跨 C/C++ 回归](../../Tests/Boundary_Regression/timestamp/timestamp_test.cpp)

### Critical 统一复制共享快照

包含 [sys_critical.h](../../User_File/System/Critical/sys_critical.h) 即可使用[快照复制接口](../../User_File/System/Critical/sys_atomic_copy.h)。适用范围为单核任务与可屏蔽中断之间的普通 RAM。写入方也要完整发布数据。

| 需要的操作 | 入口 | 用法和边界 |
| --- | --- | --- |
| 取一个标量或小型平凡结构体 | `SYS_Atomic_Copy(source)` | C++ 左值，按值返回。适用于 ISR 更新的 64 位时间戳、性能槽或 SysID 状态 |
| 把有界数据块复制到已有缓冲 | `SYS_Atomic_Copy_Bytes(dst, src, size)` | C 与 C++ 可用。两端有效且不重叠。BMI088 在临界区外构造矩阵或四元数，区内只复制分量 |
| 读取完整健康信息 | `Sys_Health_GetSnapshot(&snapshot)` | 调用方检查返回值，保留 ABI、首尾序号与偶数校验 |
| 多字段一致性、条件更新或读改写 | `SYS_Enter_Critical()` 和 `SYS_Exit_Critical(saved)` | 一次保存和恢复原 PRIMASK，覆盖完整事务。先后取两份独立副本可能跨过一次更新 |

复制长度决定屏蔽中断的时间。不要在临界区内调用 RTOS、等待总线或格式化输出。PRIMASK 无法阻止 DMA、NMI 或调试器访问。DMA 缓冲仍需遵守所有权和缓存约定，调试器仍需按发布序号检查一致性。这里的 RAM 快照与黑匣子的故障波形快照用途不同。

## 两个由应用主动调用的策略

### PowerControl 用同一比例缩放一组力矩

`PowerControl` 接收同一批电机的目标力矩（N·m）、同轴角速度（rad/s）和功率上限（W），当前 `POWER_CONTROL_MAX_MOTORS` 为 4。从 `Init` 开始，每一周期依次调用 `Set_Input`、`TIM_Calculate_PeriodElapsedCallback`、`Get_Output`。计算会消费这一帧，缺少新输入或输入非法时本轮输出清零。由同一任务拥有对象，或由调用方实现同步。协议单位换算和最终发送由应用负责。[公开接口](../../User_File/Application/PowerControl/power_control.h) · [计算实现](../../User_File/Application/PowerControl/power_control.cpp)

计算先扣除保留功率。静态功耗和与转速绝对值相关的摩擦损耗构成基线；正向机械功率随共同力矩比例一次变化，铜耗随其平方变化。预测超出预算时求解限幅比例，并用同一比例乘各电机的目标力矩，维持请求的力矩分配关系。若可用预算不足以覆盖基线，比例降为零，应用可读取 `budget_below_baseline` 区分这一情形。结构体接口使用 float，实现中的功率累加和求根使用 double。

启用在线辨识后，每个时间对齐的实测功率样本最多调用一次 `Update_Identification`，传入实际力矩与速度。代码从功率中扣掉静态及机械分量，用速度绝对值之和与力矩平方和更新方向遗忘 RLS。回馈工况、非法数或缺乏有效激励会拒绝这次更新。估计超出配置上界时以最近可用系数重建；应用可用 `Get_Model_Coefficients` 查看当前系数，用 `Reset_Identification` 恢复初始值。[RLS 算法契约](algorithms.md)

### SpinMode 转换平移指令并给出相对角速度补偿

`SpinMode` 先用 `Init` 设定对齐零点和模式，再由调用方提供 `Set_theta` 的相对角及 `Set_MoveTarget` 的速度。角度用 rad，平移速度用 m/s，角速度用 rad/s。调用 `TIM_Calculate_PeriodElapsedCallback()` 后再用 `Get_Output()` 取结果。计算扣除零点，将平移指令从旋转平台坐标转换到底盘坐标；三个模式均直通角速度指令，应用负责生成该指令和限幅。[坐标与接口约定](../../User_File/Application/SpinMode/spin_mode.h) · [模式实现](../../User_File/Application/SpinMode/spin_mode.cpp)

在 `SpinMode_GIMBAL_FOLLOW` 模式，`forward` 为零；在 `SpinMode_GIMBAL_LOCK` 与 `SpinMode_CHASSIS_FOLLOW` 模式，它等于输出角速度的负值，单位仍为 rad/s。应先确认速度反馈使用的参考系，避免对同一次底盘转动重复补偿。`Set_WorldTarget` 保存供上层读取的角度，当前平移与角速度计算均不使用它。现有控制任务为应用预留了调用位置。

## 八个线程如何交接工作

例如，电机反馈超时后，`Status_Task` 在巡检中记录掉线。若健康许可从允许变为禁止，它还会触发故障快照。`Control_Task` 在下一拍检查许可并执行应用的停机分支，继续采样。`Storage_Task` 把事件和快照写入 Flash。之后从终端输入 `event list previous` 时，`Transport_Task` 提交读取请求，等存储任务返回后再打印这一页。

改业务时打开下表中的源码。函数名对应 [user_task.h](../../User_File/Task/user_task.h) 的声明，[freertos.c](../../Core/Src/freertos.c) 负责创建线程。栈大小和优先级见[内存与调度](../architecture/memory_dma_rtos.md)。

| 任务入口 | 何时运行 | 职责与应用接入位置 |
| --- | --- | --- |
| [`Control_Task`](../../User_File/Task/Control_Task.cpp) | TIM4 每 1 ms 设置标志 `0x0001`。 | 循环前初始化电机和绑定录波变量。在 [`SYS_Control.Begin()`](../../User_File/System/Control/sys_control.cpp) 后检查许可，分别写控制和停机动作。两条分支都调用 `End()` 完成采样与计时。 |
| [`Can_Tx_Task`](../../User_File/Task/Can_Tx_Task.cpp) | 收到提交通知或等待满 1 个内核节拍。 | 处理总线恢复、一次性队列和周期槽。应用通过驱动提交目标，同一总线和 ID 的周期槽只保留最新待发值。执行结果看设备反馈。 |
| [`BMI088_Task`](../../User_File/Task/BMI088_Task.cpp) | 样本入队置位 `0x0001`，FIFO 需续传置位 `0x0002`。 | 先处理续传，再按队列逐帧执行 VQF。批次结束时尝试发布健康计数和欧拉角，最短发布间隔 5 ms。上层融合可接入下一行的任务。 |
| [`Ins_Task`](../../User_File/Task/Ins_Task.cpp) | 默认阻塞等待 `0x0001`，尚未接入唤醒源。 | 为轮速、视觉或导航融合预留。可从数据源通知 `InsTaskHandle` 或改用周期等待。默认栈 1 KiB，接入矩阵运算前先核对栈需求。 |
| [`TIM1msTask`](../../User_File/Task/TIM_1ms_Task.cpp) | 按 1 ms 绝对节拍调度，逾期后重排。 | 把短小的周期工作加到 `TIM_1ms_Callback_Table`。同一拍的回调依次执行，避免阻塞。主控制环由 TIM4 独立唤醒。 |
| [`Status_Task`](../../User_File/Task/Status_Task.cpp) | 每 50 ms 巡检。 | 额外探针在循环前注册。[`SYS_Status.Update()`](../../User_File/System/Health/sys_status.cpp) 更新健康、观察状态变化并控制声光提示。短于巡检周期的异常可由检测方主动调用 `SYS_Event.Warn()` 等接口。 |
| [`Storage_Task`](../../User_File/Task/Storage_Task.cpp) | 有积压时连续处理，空闲延时 5 个节拍，导出期间每轮延时 1 个节拍。 | 挂载前注册应用参数。[存储服务](../../User_File/System/Storage/sys_storage_service.cpp) 管理参数、崩溃归档、A/B 波形、事件和快照。导出期间持有读锁并轮询 MSC。 |
| [`Transport_Task`](../../User_File/Task/Transport_Task.cpp) | 每轮处理结束后延时 1 个节拍。 | [`SYS_Transport`](../../User_File/System/Transport/sys_transport.cpp) 先处理 CLI，再按 `eric.div_ticks` 分频发送遥测。初始化后可替换通道或绑定串口回调。循环里宜分批解包，避免拖慢终端和遥测。 |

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

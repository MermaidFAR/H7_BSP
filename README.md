# CAT_BSP (`H7_BSP`)

简体中文 · [English](README.en.md)

**面向 RoboMaster 与机器人控制的 STM32H7 实时嵌入式框架。**

CAT_BSP（仓库名 `H7_BSP`）围绕板级外设、设备驱动、控制/估计算法与系统服务提供可复用的工程框架。参考硬件为 **达妙 DM-MC02（STM32H723VGT6 / Cortex-M7 @ 480 MHz）**，基于 **STM32 HAL + FreeRTOS (CMSIS-RTOS V2)**，使用 **GNU Arm + CMake + Ninja** 构建，自有嵌入式固件遵循 **C with Classes** 风格。

> [!WARNING]
> **CubeMX 维护须知**：请使用 **STM32CubeMX 6.15.0 + STM32Cube FW_H7 V1.12.1** 打开 [H7_BSP.ioc](H7_BSP.ioc)，遇到版本提示时务必选择 **Continue**，**严禁选择 Migrate**。升级固件包可能覆盖 `Middlewares/` 中的 FreeRTOS（V10.3.1），导致 SystemView 跟踪宏与 `User_Config/FreeRTOS_Patch/` 补丁不兼容。

## 设计要点

- **STM32H7 内存域与 DMA 划分**：通过自有链接脚本与 MPU 配置划出 `RAM_DMA`（64 KiB 不可缓存区），DMA1/DMA2 收发缓冲统一放入 `.dma_buffer`，规避 D-Cache 一致性与 DTCM 不可达问题。
- **低抖动三路 CAN 通信**：三总线独立异步命令队列（消除跨总线队头阻塞）、周期最新值覆盖槽、同一 `(FDCAN, ID)` 一对多回调分发（兼容多台达妙电机共享 `master_id`），以及事件驱动 + 1 ms 超时兜底的 `Can_Tx_Task`。
- **NVIC 抢占优先级分层**：基准定时、IMU SPI/DMA/EXTI、FDCAN、辅助定时、UART DMA、OSPI/MDMA 与 USB 分层配置，并与 `H7_BSP.ioc` 同步。
- **整车健康监控与实时观测**　`SYS_Health` 以 20 Hz 汇总初始化错误、IMU、Flash、电源电压和已注册设备的状态。DJI、DM 的 `Init()` 和 `QD4310_Init()` 自动注册电机探针，遥控器、视觉等设备可调用 `Sys_Health_Register_Device()` 接入。`SYS_Control.Is_Safe()` 综合健康状态和导出联锁，返回本拍的运动许可。WS2812 与蜂鸣器提示状态，Ozone / GDB 可通过序列号读取一致快照。
- **C with Classes 风格**：C++ 构建关闭异常与 RTTI，控制和驱动热路径使用定长数据结构。启动时 FreeRTOS 从 `heap_5` 分配任务与消息队列。

## 快速开始

### 1. 工具链与构建

准备 **CMake ≥ 3.22**、**Ninja** 与 **GNU Arm Embedded 工具链**（确保 `arm-none-eabi-gcc` / `arm-none-eabi-g++` 可用）：

```bash
git clone https://github.com/MermaidFAR/H7_BSP.git CAT_BSP
cd CAT_BSP

# Debug 构建 (-Og -g3) -> build/Debug/H7_BSP.elf
cmake --preset Debug
cmake --build --preset Debug --parallel

# Release 构建 (-Os -g0) -> build/Release/H7_BSP.elf
cmake --preset Release
cmake --build --preset Release --parallel
```

构建配置见 [CMakePresets.json](CMakePresets.json)，链接映射输出为同目录下的 `H7_BSP.map`。

### 2. 烧录与调试

- **烧录与探针**：OpenOCD 探针配置及脚本位于 [User\_Config/](User_Config)，支持 DAPLink / ST-Link。
- **源码调试**：使用 SEGGER Ozone 打开 [H7\_BSP.jdebug](H7_BSP.jdebug)（或用 GDB 加载 Debug ELF），展开 `SYS_Health` 查看整车健康与 DWT 计时统计，展开 `BSP_BMI088` 查看姿态与传感器状态。
- **调度分析**：使用 SEGGER SystemView 打开 [H7\_BSP.SVPrj](H7_BSP.SVPrj) 查看任务抢占、中断耗时与栈水位。
- **曲线遥测**　`EricTool_USB` 和 `EricTool_UART` 支持 JustFloat。默认 USB 发送姿态，通道绑定见 [sys_transport.cpp](User_File/System/Transport/sys_transport.cpp)。接收 `variable:value#` 时，需在 `Init()` 传入变量名表，由应用读取并校验索引和值后再调参。默认 [USB 初始化](User_File/System/Init/sys_init.cpp) 未配置变量名表。
- **复合 USB 与命令行**：默认 CherryUSB 提供 CDC0（EricTool）、CDC1（CLI）、WinUSB 和只读 MSC。在 CDC1 或 RTT 通道 0 输入 `help` 查看十二组业务命令，`motor list` 查询电机，`health` 查看 ABI v6 与 8 个 DWT 计时槽，`eric winusb` / `eric cdc` 切换遥测通道。构建时传入 `-DH7_USB_USE_CHERRYUSB=OFF` 可切回 ST 单 CDC，此时 CLI 仍走 RTT。
- **停机日志导出（CherryUSB）**　按住板载 Key 上电，或在运动许可关闭后输入 `msc on`。从只读 FAT16 卷复制运行目录、波形、快照和事件文件。导出期间禁止运动与 SysID 激励。主机弹出卷后执行 `msc off`。

**终端入门**　打开 CDC1，选择 UTF-8、等宽字体、至少 80 列，行尾设为 CR 或 LF。即使没看到 `CAT_BSP>`，也可直接输入 `help` 并回车。用 `motor list` 查看已注册电机，`event list previous` 查上轮事件，`event fault previous` 查上轮最近一次故障。健康故障的快照栏只匹配同次运行、触发时间完全相同的 `HEALTH_STOP` 快照，未匹配时显示 `Snapshot -`。[查询电机、参数与故障](docs/modules/system_and_apps.md#用-usb-终端查电机与故障)

**无板演示**　按[本机 CLI 教程](docs/modules/system_and_apps.md#在本机演示-cli)编译后，运行 `./build/CLI/cli_test demo`。用模拟电机重放一次掉线，按事件时间[找到快照中的采样行](docs/modules/system_and_apps.md#跟着一次掉线读快照)。业务接入位置见[八个任务的分工](docs/modules/system_and_apps.md#八个线程如何交接工作)。

**重启后排查**　默认在主电源稳定 250 ms 后自动开始录波，A/B 两区保留最近两次有效运行。若启动时有待归档的崩溃记录，挂载时会尝试切换到手动模式。应用提前提交的显式启动请求仍然有效。先用 `blackbox status` 查模式和分区，`event list startup` 查启动异常，`snapshot list` 查快照，`crash show` 查崩溃记录。手动模式下，先导出所需日志并退出导出模式，再用 `blackbox start` 请求开始录波。升级后 A、B 区首次使用时会复用原有波形空间，请在升级前导出需要保留的旧数据。详见[系统服务指南](docs/modules/system_and_apps.md)。

### 3. 最小接入示例

TIM4 每毫秒唤醒一次 [Control_Task.cpp](User_File/Task/Control_Task.cpp)。[控制服务](User_File/System/Control/sys_control.cpp) 在 `Begin()` 中更新运动许可，在 `End()` 中按采样频率录波并统计耗时。正常和停机分支都要执行 `End()`。下例可替换现有的 `Control_Task`，在两条分支后都尝试发布偏航角。同一工程只保留一份任务实现。

```cpp
#include "bsp_bmi088.h"
#include "sys_blackbox.h"
#include "sys_control.h"
#include "user_task.h"

enum { BB_YAW_RAD = 2 };

extern "C" void Control_Task(void *argument)
{
    (void) argument;
    // 初始化电机和控制器。

    for (;;)
    {
        SYS_Control.Begin();
        const Class_Matrix_f32<3, 1> euler = BSP_BMI088.Get_Euler_Angle();
        if (SYS_Control.Is_Safe())
        {
            // 计算控制量并更新电机目标。
        }
        else
        {
            // 复位积分，并按电机协议发送失能或零力矩指令。
        }

        SYS_Blackbox.Set_Value(BB_YAW_RAD, euler[0][0]);
        SYS_Control.End();
    }
}
```

自定义通道为 2～15，每个通道选一种方式。`SYS_Blackbox.Set_Value(channel, value)` 向未绑定变量的 `float` 通道发布临时值，通道下次采样时只取最新值。录波尚未开始、已关闭、已冻结或正在导出时，发布返回 `false`。持续采样可在录波开始前用 `SYS_Blackbox.Register(channel, &value)` 绑定长期有效的变量。详见[黑匣子使用说明](docs/modules/system_and_apps.md)。

构建时传入 `-DH7_ENABLE_CLI=OFF` 可移除调试命令行。[系统辨识](User_File/System/Control/sys_identification.h)、遥测和黑匣子仍可由应用使用。保留 CherryUSB 时，仍可按住板载 Key 上电导出日志。ST 单 CDC 模式不提供 MSC。

### 4. 自定义周期回调

打开 [TIM_1ms_Task.cpp](User_File/Task/TIM_1ms_Task.cpp) 中的 `TIM_1ms_Callback_Table`。8 个板载回调和应用回调共用一张表，定义好函数后加入 `{5, User_5ms_Callback},` 即可每 5 ms 执行一次。周期设为 0 可停用一行。调整板载周期前检查相应驱动时序，详见[周期回调说明](docs/modules/system_and_apps.md)。

## 开发文档

从 [CAT\_BSP 文档中心](docs/index.md) 按任务查找构建步骤、总线与器件接口、算法示例和移植清单；[系统总览](docs/architecture/overview.md) 说明启动顺序与任务分工。下载 [离线架构浏览器](Assets/Architecture/CAT_BSP_Architecture.html) 后，可在本地浏览器中搜索源码模块并查看依赖关系。

## 系统架构

```mermaid
graph TD
    App[Application / Task] --> Device["Device: 电机与板载器件"]
    App --> Algo[Middleware / Algorithm]
    App --> Sys["System: Control / Health / Storage / Transport / CLI"]
    Device --> BSP["BSP: CAN / UART / SPI / USB / OSPI / ADC"]
    Sys --> BSP
    BSP --> HAL[STM32 HAL / CMSIS]
    App --> RTOS[FreeRTOS / CMSIS-RTOS V2]
```

### 工程目录

```text
User_File/
├── BSP/                    外设总线驱动（CAN、UART、SPI、USB、OSPI、ADC）
├── Device/
│   ├── Onboard/            板载器件（BMI088、W25Q64JV、Power、WS2812、Buzzer、Key）
│   └── Peripheral/         外接器件（DJI / DM / QD4310 电机、EricTool 调试工具）
├── Middleware/
│   └── Algorithm/          控制、优化、轨迹、观测、滤波、策略、辨识与数学库（30 模块）
├── System/
│   ├── Callback/           HAL 弱回调统一路由（TIM / EXTI / SPI / OSPI）
│   ├── CLI/                embedded-cli（CDC1 / RTT 0）
│   ├── Control/            1 kHz 控制周期与系统辨识服务
│   ├── Critical/           统一临界区原语（sys_critical.h）
│   ├── Fault/              CmBacktrace 异常回溯与 RAM_D3 崩溃记录
│   ├── Health/             20 Hz 整车健康监控与安全判定（SYS_Health）
│   ├── IMU/                VQF 姿态与零偏估计参数配置
│   ├── Init/               外设与器件统一初始化及错误掩码
│   ├── Profile/            DWT 执行时间统计与超时计数
│   ├── Storage/            FlashDB、参数表、事件、黑匣子与只读 Virtual FAT16
│   ├── Transport/          USB 启动与遥测分频
│   └── Timestamp/          1 MHz 硬件微秒时间戳基准
├── Task/                   CMSIS-RTOS V2 任务入口（1 kHz 控制、CAN 发送、IMU 解算、存储等）
└── Application/            应用级控制策略（SpinMode、PowerControl）
Core/                       CubeMX 生成的启动、外设与 FreeRTOS 配置
Drivers/                    STM32H7 HAL / CMSIS 驱动
Middlewares/                FreeRTOS、USB Device、CMSIS-DSP
Third_Party/                FlashDB、CmBacktrace、CherryUSB、embedded-cli
USB_DEVICE/                 ST USB CDC 接口实现（兼容回退路径）
User_Config/                自有链接脚本、FreeRTOS heap_5 补丁与探针烧录配置
SystemView/                 SEGGER SystemView 与 RTT
Tests/                      主机端算法、驱动边界与系统 HIL 回归测试套件
tools/                      策略权重导出、波形和事件解析脚本
docs/                       CAT_BSP 中文开发者手册与架构图生成/校验脚本
Assets/                     离线架构 SVG 图集、交互式 HTML 与清单 JSON
cmake/                      GNU Arm / Clang 工具链与 CubeMX 构建接入
```

### 模块能力总览

| 类别 | 已提供组件 | 源码与文档入口 |
| :--- | :--- | :--- |
| **外设总线 (BSP)** | FDCAN 队列发送、周期发送与接收分发，UART DMA+IDLE 双缓冲与错误恢复，SPI DMA/同步，CherryUSB 复合设备或 ST CDC，OSPI，ADC | [User\_File/BSP](User_File/BSP) · [总线手册](docs/modules/bsp.md) |
| **电机驱动** | DJI（M2006 / M3508 / GM6020）、达妙（MIT / 位置速度 / 速度 / 力位）、QDrive QD4310 | [DJI 文档](User_File/Device/Peripheral/Motor/DJImotor/dji_motor.md) · [达妙文档](User_File/Device/Peripheral/Motor/DMmotor/dm_motor.md) · [器件手册](docs/modules/devices.md) |
| **惯性传感** | BMI088 FIFO / SPI DMA 采集、恒温加热 PWM 电压补偿、VQF 姿态与零偏估计 | [BMI088](User_File/Device/Onboard/BMI088) · [sys\_imu](User_File/System/IMU) |
| **板载器件** | W25Q64JV 外部 Flash、24 V/5 V 电源输出与电压采样、WS2812、蜂鸣器、按键 | [Onboard](User_File/Device/Onboard) |
| **经典控制与轨迹** | PID（微分先行 / D 支路 IIR / 变速分离积分）、SMC 滑模、DOB 扰动观测、三阶 S 曲线、Sugeno 模糊推理 | [Algorithm](User_File/Middleware/Algorithm) · [算法目录](docs/modules/algorithms.md) |
| **现代、优化与安全控制** | 定长 LQR、CBF 标量解析与 QP 安全滤波、Conic-TinyMPC（盒/球/摩擦锥 ADMM）、DAQP 短时域凝聚 MPC、DAQP 双精度对偶有效集 QP、一/二阶 ESO、线性 ADRC + TD | [LQR](User_File/Middleware/Algorithm/LQR/alg_lqr.h) · [CBF](User_File/Middleware/Algorithm/CBF/alg_cbf.h) · [MPC](User_File/Middleware/Algorithm/MPC) · [QP](User_File/Middleware/Algorithm/QP/alg_qp_daqp.h) · [ESO](User_File/Middleware/Algorithm/ESO/alg_eso.h) · [ADRC](User_File/Middleware/Algorithm/ADRC/alg_adrc.h) |
| **估计与滤波** | Kalman、EKF、VQF、Alpha-Beta 变步长滤波、RLS 递推最小二乘、FIR / IIR、One Euro、多项式拟合微分 | [Filter](User_File/Middleware/Algorithm/Filter) · [RLS](User_File/Middleware/Algorithm/RLS) |
| **策略与系统辨识** | 零堆定长 Policy（MLP / PyTorch GRUCell 推理）、SysID（16 位 PRBS 与线性/对数扫频）；默认 1 kHz 控制模板将激励写入 500 Hz 黑匣子而不直接驱动电机 | [Policy](User_File/Middleware/Algorithm/Policy) · [SysID](User_File/Middleware/Algorithm/SysID) · [权重导出](tools/export_policy_weights.py) |
| **数学与容器** | Basic、Complex、定长 Matrix、Quaternion、Slope、FSM、Queue、Pulse 周期分频 | [Algorithm](User_File/Middleware/Algorithm) |
| **应用策略** | SpinMode（云台/底盘坐标变换与小陀螺速度前馈）、PowerControl（底盘功率限制与 RLS 辨识） | [SpinMode](User_File/Application/SpinMode) · [PowerControl](User_File/Application/PowerControl) · [系统与应用](docs/modules/system_and_apps.md) |
| **存储与导出** | W25Q64JV 上的参数、崩溃归档、A/B 波形、事件与独立快照，停机时只读导出 | [Storage](User_File/System/Storage) · [协议说明](docs/architecture/blackbox_bb02.md) · [波形解析](tools/parse_blackbox.py) · [事件解析](tools/parse_events.py) |
| **系统与调试** | 统一初始化、临界区、回调分发、微秒时间戳、整车健康快照、DWT 计时与实测最大耗时、CmBacktrace、embedded-cli、EricTool（USB/UART） | [System](User_File/System) · [EricTool](User_File/Device/Peripheral/EricTool) |

## 硬件与实时性设计

**统一时间与快照接口**　C 和 C++ 均可用 `SYS_Timestamp_Get_Microsecond()` 取当前微秒时间，用 `SYS_Atomic_Copy_Bytes` 将少量数据复制到已有缓冲区。C++ 还可用 `SYS_Control.Get_Cycle_Start_us()` 读取控制周期起点，用 `SYS_Atomic_Copy` 读取可平凡复制的小型共享值。[使用边界与旧接口](docs/modules/system_and_apps.md#timestamp-统一使用-64-位整数微秒)

### 1. STM32H7 内存与 DMA 布局

默认 CherryUSB 构建在 64 KiB 的 DMA 专用区占用 28,352 B。余量与普通 D1 RAM 分区独立。见 [DMA 占用明细与裁剪测算](docs/architecture/memory_dma_rtos.md#ram_dma-还剩多少哪些缓冲可以精简)。

工程通过 [h7\_memory.ld](User_Config/Linker/h7_memory.ld) 与 MPU 配置管理内存，FreeRTOS 采用 `heap_5`（默认总量 64 KiB = 48 KiB DTCMRAM + 16 KiB RAM_D1，DTCMRAM 份额可通过 `H7_FREERTOS_DTCM_HEAP_SIZE` 调整）：

| 内存区域 | 起始地址 | 大小 | 用途与约束 |
| :--- | :--- | :--- | :--- |
| `DTCMRAM` | `0x20000000` | 128 KiB | 普通数据、栈、部分 FreeRTOS heap；DMA1/DMA2 不可直接访问 |
| `RAM_DMA` | `0x24000000` | 64 KiB | `.dma_buffer`（32 字节对齐）；MPU 配为共享、不可缓存，无需手工 D-Cache 维护 |
| `RAM_D1` | `0x24010000` | 256 KiB | `.ram_d1_data` 与部分 FreeRTOS heap |
| `RAM_D2` / `RAM_D3` | `0x30000000` / `0x38000000` | 32 / 16 KiB | `RAM_D3` 起始 4 KiB 用于 `.noinit_crash`，DMA 可达性按控制器核对 |

### 2. NVIC 抢占优先级分层

下表列出主要应用外设的抢占优先级。数值越小优先级越高，各项子优先级为 `0`，配置见 [H7\_BSP.ioc](H7_BSP.ioc)。

| 抢占优先级 | 中断源 | 职责 |
| :--- | :--- | :--- |
| **5** | `TIM4`、`TIM5` | 1 kHz 控制节拍唤醒、1 MHz 硬件微秒时间戳基准 |
| **6** | `SPI2`、`DMA1_Stream0/1`、`EXTI15_10` | BMI088 陀螺仪/加速度计中断与高频 SPI DMA 采集 |
| **7** | `FDCAN1/2/3`（IT0 / IT1） | 电机与外设 CAN 实时收发 |
| **8** | `TIM7`、`TIM8_UP_TIM13` | 辅助定时与外设控制 |
| **9** | `USART1/2/3/6/10`、`UART5/7`、其余 `DMA1/2` | 串口 DMA 通信与遥测 |
| **10** | `OCTOSPI2`、`MDMA`、`DMA2_Stream5` | 外部 Flash 与 ADC 采样 |
| **11** | `OTG_HS` | USB 设备通信 |

### 3. 整车健康监控与声光联动

[Status_Task.cpp](User_File/Task/Status_Task.cpp) 每 **50 ms（20 Hz）** 汇总初始化错误、IMU、Flash、电源电压及已注册设备的状态，写入 `SYS_Health`（`ABI_Version = 6`）。默认欠压阈值为 `SYS_HEALTH_MIN_POWER_V = 18.0f`。外部读取时核对 `ABI_Size`，确认 `Sequence` 与 `Sequence_End` 相等且为偶数，并且读取前后 `Sequence` 未变化。

| 整车状态 (`Overall_State`) | WS2812 指示灯 | 蜂鸣器提示 | 常见原因 (`Reason`) |
| :--- | :--- | :--- | :--- |
| `HEALTH_OK` | 绿灯常亮 | 静音 | 电源正常，必需设备在线，无告警 |
| `HEALTH_STARTING` / `HEALTH_UNINIT` | 青灯闪烁 | 静音 | 启动等待首帧（1 s 窗口）或外设未初始化 |
| `HEALTH_WARN` | 蓝灯闪烁 | 静音 | IMU 可恢复异常，或可选设备离线、故障。单独出现时不撤销运动许可 |
| `HEALTH_OFFLINE` | 黄灯慢闪 | 切入时 800 Hz 短鸣 | 必需设备超过启动窗口仍无首帧（`NO_DATA`）或中途超时（`STALE`） |
| `HEALTH_FAULT` | 红灯快闪 | 每秒 2400 Hz 短鸣 50 ms | 硬件初始化失败（`INIT_FAILED`）、欠压、电机故障或时间戳异常 |

- **调试静音**：在 Ozone / GDB 中将 `SYS_Health_Buzzer_Mute` 置 `1`（或调用 `Sys_Health_Set_Buzzer_Mute(true)`）即可静音，不影响灯效与 `Sys_Health_Is_Safe()` 安全判定。
- **遥测绑定**：`EricTool_USB` 与 `EricTool_UART` 均支持 `Set_Data(channels, count)` 浮点指针数组接口，可直接绑定 `&SYS_Health.Power_Voltage_V`。USB 默认按 yaw、pitch、roll 顺序发送 BMI088 欧拉角（单位 rad），数据每 5 ms 至多刷新一次。

### 4. FreeRTOS 任务分工

应用任务的创建优先级和栈大小来自 CubeMX 的 `FREERTOS.Tasks01` 配置。配置与创建代码见 [H7\_BSP.ioc](H7_BSP.ioc) 和 [freertos.c](Core/Src/freertos.c)。

| 任务 | CMSIS 优先级 | 栈大小 | 职责 |
| :--- | :--- | ---: | :--- |
| [`BMI088Task`](User_File/Task/BMI088_Task.cpp) | `osPriorityHigh2`（42） | 8 KiB | 响应 SPI/FIFO 事件，处理陀螺仪样本、执行 VQF 姿态解算，更新 IMU 健康诊断与欧拉角遥测 |
| [`ControlTask`](User_File/Task/Control_Task.cpp) | `osPriorityHigh1`（41） | 8 KiB | 由 TIM4 以 1 kHz 唤醒，检查整车安全状态、执行 DWT 统计与黑匣子采样，提供控制与失能扩展口 |
| [`CanTxTask`](User_File/Task/Can_Tx_Task.cpp) | `osPriorityHigh`（40） | 4 KiB | 处理三路 CAN 的异步队列、周期帧与总线恢复，事件唤醒并以 1 ms 超时重试 |
| [`TransportTask`](User_File/Task/Transport_Task.cpp) | `osPriorityNormal`（24） | 8 KiB | 启动 USB 栈、服务 CDC1 / RTT 命令，并通过 EricTool 发送遥测 |
| [`TIM_1ms_Task`](User_File/Task/TIM_1ms_Task.cpp) | `osPriorityLow`（8） | 4 KiB | 分发后台周期回调，包括 Flash 超时、按键、UART 恢复、SPI 服务、ADC、灯效及每 128 ms 的 BMI088 温控 |
| [`StatusTask`](User_File/Task/Status_Task.cpp) | `osPriorityLow`（8） | 2 KiB | 以 20 Hz 汇总健康，观察事件和快照触发边沿，驱动状态灯与蜂鸣器 |
| [`InsTask`](User_File/Task/Ins_Task.cpp) | `osPriorityLow`（8） | 1 KiB | 预留惯性导航扩展口，当前阻塞等待应用事件 |
| [`StorageTask`](User_File/Task/Storage_Task.cpp) | `osPriorityLow`（8） | 4 KiB | 处理参数、崩溃归档、A/B 波形、事件、快照及停机 MSC 导出 |

## 开发约定

- **C with Classes 风格**　项目自有嵌入式固件允许使用 `class`、成员函数和已有定长数学模板。**禁用** `auto`、`lambda`、`std::initializer_list`、范围 `for`、`enum class`、`static_cast` 和 `reinterpret_cast`。新代码不引入以 `__` 开头的保留标识符，标量按值传递，单精度路径使用 `fabsf()` / `sqrtf()`。
- **并发与临界区**：统一调用 [sys\_critical.h](User_File/System/Critical/sys_critical.h) 的 `SYS_Enter_Critical()` / `SYS_Exit_Critical(primask)`，临界区保持简短，**严禁调用 RTOS API 或执行耗时协议处理**。
- **防御边界（外严内松）**：公开 API 入口与执行器最终输出严格校验；内部 `static` 函数与 1~2 kHz 热路径避免重复校验；禁止除零静默返回原值等掩盖错误的写法。
- **CAN 使用说明**　周期目标用 `CAN_Tx_Perform()`，普通管理命令用 `CAN_Tx_Submit()`，一次性运动或使能命令用 `CAN_Tx_SubmitMotion()`。带时间戳和全零停机帧的用法见[五个发送入口](docs/modules/bsp.md)。同一 `(FDCAN, ID)` 支持多个接收回调，注册表默认容量 `MAX_CAN_CALLBACKS = 32`。
- **新增模块流程**：在对应层目录添加源码 → 在 `Init()` 中绑定资源 → 在根 [CMakeLists.txt](CMakeLists.txt) 注册源码与头文件路径（用户代码已启用 `-Wextra -Wdouble-promotion -Wshadow`）→ 核对 DMA 内存段与 NVIC 优先级。

## 文档与参考

- 开发者手册：[CAT\_BSP 文档中心](docs/index.md) · [内存与实时调度](docs/architecture/memory_dma_rtos.md) · [上手与移植指南](docs/guides/getting_started_and_porting.md)
- 电机驱动说明：[DJI 电机驱动](User_File/Device/Peripheral/Motor/DJImotor/dji_motor.md) · [达妙电机驱动](User_File/Device/Peripheral/Motor/DMmotor/dm_motor.md)
- 版本变更记录：[CHANGELOG.md](CHANGELOG.md)
- 官方硬件参考：ST AN4891（STM32H7 系统架构与性能）、ST AN4839（STM32F7/H7 一级缓存）

## 许可与致谢

CAT_BSP 中由 MermaidFAR 持有版权的原创代码采用 [MIT 许可证](LICENSE)，允许在保留版权和许可声明的前提下使用、修改、分发及用于商业项目。STM32 HAL、CMSIS、FreeRTOS、SEGGER 及 `Third_Party/` 下各组件保留各自原有版权与许可条款：[FlashDB](Third_Party/FlashDB/LICENSE)（Apache-2.0）、[CmBacktrace](Third_Party/CmBacktrace/LICENSE)（MIT）、[CherryUSB](Third_Party/CherryUSB/LICENSE)（Apache-2.0）、[embedded-cli](Third_Party/embedded-cli/LICENSE)（MIT）。

- 感谢 **Kylin-6** 贡献达妙电机驱动、初版使用说明和 DJI 电机原始驱动（[PR #4](https://github.com/MermaidFAR/H7_BSP/pull/4)、[PR #5](https://github.com/MermaidFAR/H7_BSP/pull/5)）。
- 部分驱动参考 [达妙 MC02 BSP](https://github.com/yssickjgd/damiao_mc02_bsp)，UART 实现参考 SCUT-Robotlab / 达妙 `drv_uart` 的组织方式，感谢相关开源项目与原作者。

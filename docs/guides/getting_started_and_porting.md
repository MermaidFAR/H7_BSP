# 在 DM-MC02 上构建、接入新应用与移植

第一次接手工程，先生成 Debug 固件和链接映射以确认内存布局，再接调试器上板，依次核对供电采样、IMU 安装方向、电机反馈与故障安全输出。[项目入口](../../README.md) · [启动架构](../architecture/overview.md)

## Ubuntu 与 Windows 使用相同的构建预设

工程需要 CMake 3.22 或更高版本、Ninja 和完整的 GNU Arm 裸机工具链。使用同一套安装中的 C/C++ 编译器、汇编器、链接器、标准库及配套工具。工程按 Cortex-M7 硬浮点 ABI 编译，并用 `--specs=nano.specs` 链接。安装发行版拆分的软件包时，还需确认 Arm 目标端的 C/C++ 头文件、newlib-nano 和 C++ 库齐全。[构建清单](../../CMakeLists.txt) · [工具链配置](../../cmake/gcc-arm-none-eabi.cmake)

在 Ubuntu 的 Bash 中进入工程根目录，确认命令来源。

```bash
command -v cmake ninja arm-none-eabi-gcc arm-none-eabi-g++ arm-none-eabi-objcopy arm-none-eabi-size
cmake --version
```

Windows 安装相应的原生 CMake、Ninja 和 GNU Arm 工具链。在能访问工程的 PowerShell 中检查各命令，再从同一终端执行构建。如果已有另一套 Windows 或 Linux 构建产物，应在各自工作副本中配置；CMake 缓存记录了编译器和源目录的绝对路径。

```powershell
Get-Command cmake,ninja,arm-none-eabi-gcc,arm-none-eabi-g++,arm-none-eabi-objcopy,arm-none-eabi-size | Select-Object Name,Source
cmake --version
```

以下命令在 Bash 和 PowerShell 中都可使用。先检查项目所用浮点 ABI 对应的链接配置与库。每行都应返回可访问的文件路径。若只返回文件名，请补齐目标库或检查当前选中的工具链。

```shell
arm-none-eabi-g++ -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -print-file-name=nano.specs
arm-none-eabi-g++ -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -print-file-name=libc_nano.a
arm-none-eabi-g++ -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -print-file-name=libstdc++_nano.a
```

先配置，再构建同名预设。Debug 用于源码调试，Release 用于核对发布配置下的代码尺寸和内存余量。[预设定义](../../CMakePresets.json)

```shell
cmake --preset Debug
cmake --build --preset Debug --parallel
cmake --preset Release
cmake --build --preset Release --parallel
```

输出分别位于 `build/Debug` 和 `build/Release`，每份 `H7_BSP.elf` 应配合同目录的 `H7_BSP.map` 使用。配置输出会给出项目链接脚本的位置。若重新生成工程后报链接器选项变化，应核对 CMake 选中的脚本是否仍为 [`User_Config/Linker/h7_memory.ld`](../../User_Config/Linker/h7_memory.ld)。回到默认脚本会让 DMA 缓冲失去专用区域。[链接器接入](../../User_Config/Linker/h7_linker.cmake)

按实物选择 [DAPLink](../../User_Config/daplink.cfg) 或 [ST-Link](../../User_Config/stlink.cfg) 配置。核对调试工具识别的芯片型号与片内 Flash 容量，当前 STM32H723VG 链接布局为 1024 KiB。不同版本的 OpenOCD 目标脚本对配置变量的处理可能不同，下载前请确认实际探测结果。

## 重新生成 CubeMX 工程时选择 Continue

用 **STM32CubeMX 6.15.0** 和 **STM32Cube FW_H7 V1.12.1** 打开工程。遇到版本提示选 **Continue**，不要点 **Migrate**。升级包可能替换当前 FreeRTOS V10.3.1 源码，而本工程在移植层加入了 SystemView 的 SysTick 跟踪，并为 CMSIS 的内核初始化提供自定义堆区域。单独更新其中一部分，可能导致构建失败，也可能让时间线上丢失切换事件，或令线程和消息队列从错误的区域分配。[工程版本记录](../../H7_BSP.ioc) · [FreeRTOS 补丁](../../User_Config/FreeRTOS_Patch) · [项目维护说明](../../README.md)

重新生成后检查顶层 CMake 是否继续替换原始 `port.c`、保留 `configHEAP_5_REGIONS` 的定义并接入自有链接脚本。再核对 `Core/Src/main.c` 中的 MPU 设置和初始化顺序、任务入口和优先级、中断优先级，以及调试与发布两份映射。新建应用模块时把编译单元和头文件搜索目录加入目标的现有清单；任务入口沿用已有的 C 链接约定，这样生成代码中的弱定义才能被相应 C++ 文件覆盖。[构建入口](../../CMakeLists.txt) · [任务注册](../../Core/Src/freertos.c)

## 从一个零电流台架接入电机

先确认台架对应的 FDCAN 句柄和设备 ID，给注册的实例分配覆盖运行期的存储。以 QD4310 为例，`QD4310_Init` 先调用 `Sys_Health_Register_Device` 绑定驱动的健康探针，再用 `BSP_CAN_RegisterCallback` 将反馈 ID 和上下文绑定到接收分发。后一步失败时驱动会撤销前一步。调用者应检查返回值。自有驱动或非电机外设（遥控器、视觉、传感器等）复用同一份通用注册契约，探针在 StatusTask 上下文里复制反馈时间、故障状态等数据；复制应有界，不能在探针里等待总线帧。[QD4310 注册与发送](../../User_File/Device/Peripheral/Motor/QDrive/qd4310.c) · [健康探针接口](../../User_File/System/Health/sys_health.h)

**台架示例替换现有任务。** [构建清单](../../CMakeLists.txt) 已编入 [`User_File/Task/Control_Task.cpp`](../../User_File/Task/Control_Task.cpp)。下面的代码包含完整的 `Control_Task` 定义。使用时直接替换该文件的内容，或在构建清单里用新文件替换原文件。同时编入两个同名实现会导致重复定义。保留 [`Core/Src/freertos.c`](../../Core/Src/freertos.c) 中 CubeMX 生成的弱入口和线程创建代码。

示例自行等待 TIM4 标志并处理 CAN 门控，用来验证连续两个内核节拍未收到标志时的停机路径。句柄选 `hfdcan1`，ID 选 0，接线时改成台架的实际值。许可有效时只提交零安培，电机使能由台架另行控制。示例跳过常规模板的系统辨识、同步录波和周期计时。日常业务保留 `SYS_Control.Begin()` 和 `SYS_Control.End()`，在模板预留位置接入控制计算与停机动作。接入非零控制量前，应逐项确认使能条件、反馈新鲜度与执行器动作。

```cpp
#include "bsp_can.h"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "qd4310.h"
#include "sys_critical.h"
#include "sys_safety.h"
#include "sys_timestamp.h"

static QD4310_t bench_motor;

extern "C" void Control_Task(void *argument)
{
    (void) argument;
    BSP_CAN_SetMotionAllowed(false);
    const bool registered = QD4310_Init(&bench_motor, 0, &hfdcan1);
    const uint64_t timeout_us = (uint64_t) QD4310_FEEDBACK_TIMEOUT_MS * 1000;
    uint64_t next_disable_us = 0;

    for (;;)
    {
        const uint32_t flags = osThreadFlagsWait(0x0001, osFlagsWaitAny, 2);
        if (registered && (flags & osFlagsError) == 0 && Sys_Safety_Is_Safe())
        {
            BSP_CAN_SetMotionAllowed(true);
            if (QD4310_SetCurrent(&bench_motor, 0.0f))
            {
                next_disable_us = 0;
                continue;
            }
        }

        BSP_CAN_SetMotionAllowed(false);
        BSP_CAN_DiscardPendingSlots();
        if (!registered)
        {
            continue;
        }

        // 同一临界区读取三项反馈，确保使能位和时间戳来自同一帧。
        const uint32_t primask = SYS_Enter_Critical();
        const bool received = bench_motor.feedback_received;
        const bool enabled = bench_motor.enabled;
        const uint64_t feedback_us = bench_motor.last_feedback_us;
        SYS_Exit_Critical(primask);

        const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
        const bool fresh = received && now_us >= feedback_us &&
                           now_us - feedback_us <= timeout_us;
        if ((!fresh || enabled) && now_us >= next_disable_us)
        {
            const bool queued = QD4310_Disable(&bench_motor);
            next_disable_us = now_us + (queued ? timeout_us : 1000);
        }
    }
}
```

示例把两节拍无控制标志、整车许可撤销和输出提交失败都引到停止分支。门控会撤掉待发运动命令。QD4310 的普通电流命令经过受控周期槽，即使电流为零，关门后提交也可能被拒绝。其失能命令经普通动作队列，仍可尝试发送。已入队时给设备留出反馈时间，队列繁忙时稍后重试。只有新鲜反馈中的使能位清零，才能说明设备上报了失能；断线时软件无法确认电机已经停止，需要依靠设备自身超时策略与台架的独立停机手段。整车存在多台执行器时，由同一个控制任务统一管理全局门控。[运动门控](../../User_File/BSP/CAN/bsp_can.c) · [QD4310 反馈解析](../../User_File/Device/Peripheral/Motor/QDrive/qd4310.c)

台架核对时，先看健康快照能否区分从未收到反馈、曾经在线后超时以及欠压。然后观察断线前已排队的目标值是否失效、恢复后是否仍要求应用显式决定重新使能。若使用 DJI 或达妙电机，应遵循各自的零输出或失能接口和反馈语义；同一份 CAN 帧不能跨设备协议复用。[整车健康与应用](../modules/system_and_apps.md) · [DJI 驱动说明](../../User_File/Device/Peripheral/Motor/DJImotor/dji_motor.md) · [达妙驱动说明](../../User_File/Device/Peripheral/Motor/DMmotor/dm_motor.md)

## 换到另一块 STM32H7 板时逐项对照

| 核对对象 | 要改什么，如何核实 |
| --- | --- |
| 链接与 DMA | 先查目标芯片各 SRAM 的真实容量和总线可达性，再一起调整链接 MEMORY、MPU Region 0 和窗口末端的两条断言。用 map 验证静态 DMA 缓冲以及 32 字节对齐；用真实收发验证缓存一致性。[内存与 DMA](../architecture/memory_dma_rtos.md) |
| 时钟与时间戳 | 由目标板振荡源和 APB 定时器时钟重新计算分频。当前 TIM5 每微秒计一次，长周期更新由回调扩展；TIM4 则提供 1 kHz 控制唤醒。移植后分别验证计数间隔、溢出延续和唤醒周期，否则反馈超时与姿态采样时间都会出错。[定时器](../../Core/Src/tim.c) · [系统时间戳](../../User_File/System/Timestamp/sys_timestamp.cpp) |
| IMU 与坐标 | 核对 SPI2 引脚、两路片选、外部中断脚、DMA 映射和安装方向。标定参数与安装旋转分别配置，`Set_Mount_Rotation` 要求右手正交矩阵；在初始化前检查返回值。用机体方向已知的静止摆放和单轴转动核对加速度与角速度的符号。当前整机配置只主动设置 VQF 参数。[BMI088 接口](../../User_File/Device/Onboard/BMI088/bsp_bmi088.h) · [当前 IMU 配置](../../User_File/System/IMU/sys_imu.cpp) |
| FDCAN | 核对收发器引脚、终端电阻、内核时钟与对端标称位速率。参考板 FDCAN 时钟为 120 MHz，标称预分频为 3，两个时间段为 29 和 10；算入一个同步时间量子后得到 1 Mbit/s。检查目标板的反馈 ID、帧长和接收回调，再给运动输出许可。[时钟配置](../../H7_BSP.ioc) · [FDCAN 配置](../../Core/Src/fdcan.c) |
| 供电采样与门限 | 当前电源驱动按 16 位 ADC 数据、3.3 V 参考和 11 倍分压还原母线电压。新板必须核对通道、电阻与参考电压，以已知母线电压对照遥测，再按实际供电系统设置 `SYS_HEALTH_MIN_POWER_V`。比例错误可能误报欠压，也可能放过真正的欠压。[电压换算](../../User_File/Device/Onboard/Power/bsp_power.cpp) · [健康门限](../../User_File/System/Health/sys_health.h) |
| 任务和中断 | 检查引脚和 DMA 变更后的 NVIC 分组，确认会调用内核的 ISR 位于允许的优先级。用实际流量检查队列、任务栈水位和唤醒时间，把实板记录和静态链接统计分别保存。[调度表](../architecture/memory_dma_rtos.md) |

## 提交应用改动前的代码检查

- 在驱动入口核实指针、帧长、ID、物理单位和失败返回。计算出现奇异矩阵或非有限数时，向调用者提供可见失败，并执行该设备约定的安全处理。在 ISR 或控制热路径里使用定长结构，单精度表达式使用带 `f` 的浮点常量和 `fabsf`、`sqrtf`。
- 使用项目已有类和显式类型，数组遍历用下标。保持 C 兼容回调的签名。应用侧只使用 CMSIS-RTOS v2 的 `cmsis_os2.h`。进入临界区时保存 PRIMASK，在所有退出路径复原，将 RTOS、阻塞和大段运算留在区外。
- 检查异步调用者和缓冲的生命周期，读架构图对应的实际源文件，重新构建 Debug、Release 并比对 map。把软件能复现的异常做成主机或台架回归，最终在实板核对停止、恢复、时序和水位。[总线驱动](../modules/bsp.md) · [算法参考](../modules/algorithms.md)

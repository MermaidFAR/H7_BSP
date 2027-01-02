# CAT_BSP (`H7_BSP`)

[简体中文](README.md) · English

**A real-time STM32H7 embedded framework for RoboMaster and robot control.**

CAT_BSP (`H7_BSP` on GitHub) provides reusable board support, device drivers, control and estimation algorithms, and system services. The reference board is the **Damiao DM-MC02 (STM32H723VGT6 / Cortex-M7 at 480 MHz)**. The framework uses **STM32 HAL and FreeRTOS (CMSIS-RTOS V2)** and builds with **GNU Arm, CMake, and Ninja**. Project-owned embedded firmware follows the **C with Classes** style.

> [!WARNING]
> Open [H7_BSP.ioc](H7_BSP.ioc) with **STM32CubeMX 6.15.0** and **STM32Cube FW_H7 V1.12.1**. If CubeMX displays a version prompt, select **Continue** to keep the existing firmware package. A migration can overwrite FreeRTOS V10.3.1 in `Middlewares/` and break compatibility with the SystemView trace macros and the patches in `User_Config/FreeRTOS_Patch/`.

## Key Design Points

- **STM32H7 memory and DMA** — A project-owned linker script and MPU configuration reserve `RAM_DMA` as a 64 KiB non-cacheable region. DMA1/DMA2 transmit and receive buffers live in `.dma_buffer`, avoiding D-cache coherency issues and placement in DTCM, which these controllers cannot access.
- **Low-jitter three-bus CAN** — Each bus has an independent asynchronous command queue to avoid cross-bus head-of-line blocking, periodic slots keep the latest payload, and multiple receive callbacks can share a `(FDCAN, ID)` key (supporting shared `master_id` on Damiao motors). `Can_Tx_Task` wakes on events with a 1 ms fallback timeout.
- **Tiered NVIC priorities** — The control and timestamp timers, IMU SPI/DMA/EXTI, FDCAN, auxiliary timers, UART DMA, OSPI/MDMA, and USB run at distinct priority levels matching `H7_BSP.ioc`.
- **System health and live inspection** — At 20 Hz, `SYS_Health` collects initialization errors, IMU and flash health, supply voltage, and registered device status. The DJI and DM `Init()` methods and `QD4310_Init()` register motor probes automatically. Use `Sys_Health_Register_Device()` for other peripherals. `SYS_Control.Is_Safe()` combines health and the export interlock for this tick. The WS2812 and buzzer signal status. Ozone and GDB can use the sequence counters to read a consistent snapshot.
- **C with Classes** — C++ builds disable exceptions and RTTI. Timing-critical control and driver paths use fixed-size data structures. FreeRTOS allocates tasks and message queues from `heap_5` during startup.

## Quick Start

### 1. Toolchain and Build

Install **CMake 3.22 or later**, **Ninja**, and the **GNU Arm Embedded toolchain**. Make sure `arm-none-eabi-gcc` and `arm-none-eabi-g++` are available on your `PATH`.

```bash
git clone https://github.com/MermaidFAR/H7_BSP.git CAT_BSP
cd CAT_BSP

# Debug build (-Og -g3) -> build/Debug/H7_BSP.elf
cmake --preset Debug
cmake --build --preset Debug --parallel

# Release build (-Os -g0) -> build/Release/H7_BSP.elf
cmake --preset Release
cmake --build --preset Release --parallel
```

[CMakePresets.json](CMakePresets.json) defines both build presets. The linker writes `H7_BSP.map` alongside the ELF file.

### 2. Flashing and Debugging

- **Flashing** — [User_Config/](User_Config) contains OpenOCD configurations and scripts for DAPLink and ST-Link probes.
- **Source debugging** — Open [H7_BSP.jdebug](H7_BSP.jdebug) in SEGGER Ozone (or load the Debug ELF in GDB). Expand `SYS_Health` for system health and DWT timing slots, and `BSP_BMI088` for attitude and sensor state.
- **Scheduling analysis** — Open [H7_BSP.SVPrj](H7_BSP.SVPrj) in SEGGER SystemView to inspect task preemption, interrupt timing, and stack high-water marks.
- **Telemetry** — `EricTool_USB` and `EricTool_UART` support JustFloat. The default [USB channels](User_File/System/Transport/sys_transport.cpp) stream attitude. To process `variable:value#`, pass a variable name table to `Init()` and have the application read and validate the parsed index and value before applying changes. The [default USB setup](User_File/System/Init/sys_init.cpp) supplies no table.
- **Composite USB and CLI** — CherryUSB provides CDC0 (EricTool), CDC1 (CLI), WinUSB, and read-only MSC by default. Enter `help` on CDC1 or RTT channel 0 for all twelve command families, `motor list` for registered motors, `health` for ABI v6 and eight DWT slots, and `eric winusb` / `eric cdc` to switch telemetry. Configure with `-DH7_USB_USE_CHERRYUSB=OFF` to fall back to ST single CDC with the CLI on RTT.
- **Log export with CherryUSB** — Hold the board key at boot or run `msc on` with motion disabled. Copy the run metadata, waveforms, snapshots, and events from the read-only FAT16 volume. Export blocks motion and SysID excitation. Eject the volume on the host, then run `msc off`.

**Terminal** — Open CDC1 with UTF-8, a monospace font, at least 80 columns, and CR or LF line endings. Type `help` and press Enter even if `CAT_BSP>` is missing. Use `motor list` for registered motors, `event list previous` for the previous run’s events, and `event fault previous` for its latest fault. For health faults, the snapshot field shows the ID of a `HEALTH_STOP` snapshot with the same run ID and exact trigger timestamp, or `Snapshot -` if none matches.

**Host demo** — Build [Tests/CLI](Tests/CLI) with CMake and run `./build/CLI/cli_test demo` on Linux. The firmware CLI reads simulated motor feedback and an in-memory flash device. Try `event list previous` and `snapshot list` to trace a 200 ms outage. See the [snapshot walkthrough](docs/modules/system_and_apps.md#跟着一次掉线读快照) and [eight task entry points](docs/modules/system_and_apps.md#八个线程如何交接工作).

**After a restart** — By default, recording starts after 250 ms of stable main power. The A/B banks retain the two latest valid runs. If a crash record awaits archiving at startup, the storage service tries to switch to manual mode. An explicit start request already queued by the application takes precedence. Check `blackbox status` for mode and bank, `event list startup` for startup issues, `snapshot list` for snapshots, and `crash show` for the crash record. In manual mode, export the logs you need, exit export mode, and run `blackbox start` to request a new recording. Export old logs before upgrading because each bank reuses its waveform space on first use. See the [storage guide](docs/modules/system_and_apps.md).

### 3. Minimal Control Task Example

TIM4 wakes [Control_Task.cpp](User_File/Task/Control_Task.cpp) at 1 kHz. The [control service](User_File/System/Control/sys_control.cpp) updates motion permission in `Begin()`. Call `End()` once per tick on both the normal and stop paths to sample at the configured rate and measure execution time. The example replaces the existing `Control_Task` and tries to publish yaw on both paths. Compile only one definition of the task.

```cpp
#include "bsp_bmi088.h"
#include "sys_blackbox.h"
#include "sys_control.h"
#include "user_task.h"

enum { BB_YAW_RAD = 2 };

extern "C" void Control_Task(void *argument)
{
    (void) argument;
    // Initialize motors and controllers.

    for (;;)
    {
        SYS_Control.Begin();
        const Class_Matrix_f32<3, 1> euler = BSP_BMI088.Get_Euler_Angle();
        if (SYS_Control.Is_Safe())
        {
            // Read feedback and submit control outputs.
        }
        else
        {
            // Reset integrators and send a protocol-specific stop command.
        }

        SYS_Blackbox.Set_Value(BB_YAW_RAD, euler[0][0]);
        SYS_Control.End();
    }
}
```

Choose one method per application channel (2–15). `SYS_Blackbox.Set_Value(channel, value)` publishes a temporary value to an unbound `float` channel. The next sample for that channel takes the latest value. Publishing returns `false` before a run starts, while recording is disabled or frozen, or during export. For continuous sampling, bind a long-lived variable with `SYS_Blackbox.Register(channel, &value)` before recording starts. See the [blackbox reference](docs/modules/system_and_apps.md).

Build with `-DH7_ENABLE_CLI=OFF` to omit the debug console. [SysID](User_File/System/Control/sys_identification.h), telemetry, and blackbox capture remain available to application code. With CherryUSB enabled, hold the board key at boot to export logs. The ST single-CDC build has no MSC interface.

### 4. Configure periodic callbacks

Edit `TIM_1ms_Callback_Table` in [TIM_1ms_Task.cpp](User_File/Task/TIM_1ms_Task.cpp). The eight board callbacks and your application callbacks share this table. After defining your function, add `{5, User_5ms_Callback},` to run it every 5 ms. A period of zero disables the row. Check the driver's timing assumptions before changing board service intervals.

## Developer Documentation

The [CAT_BSP documentation hub](docs/index.md) covers build and porting instructions, bus and device references, and algorithm examples in Chinese. See the [architecture overview](docs/architecture/overview.md) for startup order and task ownership. Download the [offline architecture browser](Assets/Architecture/CAT_BSP_Architecture.html) to search source modules and inspect dependencies locally.

## System Architecture

```mermaid
graph TD
    App[Application / Task] --> Device[Motors and onboard devices]
    App --> Algo[Middleware / Algorithm]
    App --> Sys[System: Control / Health / Storage / Transport / CLI]
    Device --> BSP[BSP bus drivers]
    Sys --> BSP
    BSP --> HAL[STM32 HAL / CMSIS]
    App --> RTOS[FreeRTOS / CMSIS-RTOS V2]
```

### Repository Layout

```text
User_File/
├── BSP/                    CAN, UART, SPI, USB, OSPI, and ADC drivers
├── Device/
│   ├── Onboard/            BMI088, W25Q64JV, power, WS2812, buzzer, and keys
│   └── Peripheral/         DJI, DM, and QD4310 motors and EricTool
├── Middleware/
│   └── Algorithm/          Control, optimization, trajectories, filters, policy, SysID, and math (30 modules)
├── System/
│   ├── Callback/           Shared HAL weak callback dispatch for TIM, EXTI, SPI, and OSPI
│   ├── CLI/                embedded-cli (CDC1 / RTT 0)
│   ├── Control/            1 kHz control cycle and SysID service
│   ├── Critical/           Shared critical-section primitives in sys_critical.h
│   ├── Fault/              CmBacktrace fault capture and retained RAM_D3 records
│   ├── Health/             20 Hz system health monitoring and safety queries in SYS_Health
│   ├── IMU/                VQF attitude and bias estimation settings
│   ├── Init/               Peripheral and device initialization and error flags
│   ├── Profile/            DWT execution time and budget overruns
│   ├── Storage/            FlashDB, parameters, events, blackbox, and read-only Virtual FAT16
│   ├── Transport/          USB startup and telemetry
│   └── Timestamp/          1 MHz hardware timebase for microsecond timestamps
├── Task/                   CMSIS-RTOS V2 tasks for 1 kHz control, CAN TX, IMU, storage, etc.
└── Application/            SpinMode and PowerControl
Core/                       CubeMX-generated startup, peripheral, and FreeRTOS setup
Drivers/                    STM32H7 HAL and CMSIS drivers
Middlewares/                FreeRTOS, USB Device, and CMSIS-DSP
Third_Party/                FlashDB, CmBacktrace, CherryUSB, and embedded-cli
USB_DEVICE/                 ST USB CDC interface (compatibility fallback)
User_Config/                Project linker script, FreeRTOS heap_5 patches, and probe settings
SystemView/                 SEGGER SystemView and RTT
Tests/                      Host-side algorithm, driver boundary, and system HIL regression suites
tools/                      Policy weight exporter and waveform and event parsers
docs/                       CAT_BSP developer manual and architecture diagram generator/verifier
Assets/                     Offline architecture SVGs, interactive HTML viewer, and manifest JSON
cmake/                      GNU Arm and Clang toolchains and CubeMX build integration
```

### Modules

| Category | Components | Source and Documentation |
| :--- | :--- | :--- |
| **Board support** | Queued and periodic FDCAN transmit/receive dispatch, UART DMA with IDLE detection, double buffering and error recovery, SPI DMA/synchronous transfers, CherryUSB composite or ST CDC, OSPI, and ADC | [User_File/BSP](User_File/BSP) · [BSP reference](docs/modules/bsp.md) |
| **Motor drivers** | DJI M2006, M3508, and GM6020; Damiao MIT, position/velocity, velocity, and force/position modes; QDrive QD4310 | [DJI guide](User_File/Device/Peripheral/Motor/DJImotor/dji_motor.md) · [Damiao guide](User_File/Device/Peripheral/Motor/DMmotor/dm_motor.md) · [Devices reference](docs/modules/devices.md) |
| **Inertial sensing** | BMI088 FIFO and SPI DMA capture, supply-voltage compensation for the PWM heater, VQF attitude and bias estimation | [BMI088](User_File/Device/Onboard/BMI088) · [sys_imu](User_File/System/IMU) |
| **Onboard devices** | W25Q64JV external flash, 24 V and 5 V outputs and voltage sampling, WS2812, buzzer, and keys | [Onboard](User_File/Device/Onboard) |
| **Classical control & trajectories** | PID (derivative on measurement, D-term IIR, variable-rate integral separation), sliding-mode control, disturbance observer, third-order S-curves, and Sugeno fuzzy inference | [Algorithm](User_File/Middleware/Algorithm) · [Algorithm catalog](docs/modules/algorithms.md) |
| **Modern, optimization & safety control** | Fixed-size LQR, scalar and QP CBF safety filters, Conic-TinyMPC (box/ball/friction-cone ADMM), DAQP condensed short-horizon MPC, DAQP double-precision dual active-set QP, 1st/2nd-order ESO, and linear ADRC + TD | [LQR](User_File/Middleware/Algorithm/LQR/alg_lqr.h) · [CBF](User_File/Middleware/Algorithm/CBF/alg_cbf.h) · [MPC](User_File/Middleware/Algorithm/MPC) · [QP](User_File/Middleware/Algorithm/QP/alg_qp_daqp.h) · [ESO](User_File/Middleware/Algorithm/ESO/alg_eso.h) · [ADRC](User_File/Middleware/Algorithm/ADRC/alg_adrc.h) |
| **Estimation and filtering** | Kalman, EKF, VQF, variable-step Alpha-Beta, recursive least squares, FIR/IIR, One Euro, and polynomial-fit differentiation | [Filter](User_File/Middleware/Algorithm/Filter) · [RLS](User_File/Middleware/Algorithm/RLS) |
| **Policy and system identification** | Zero-heap fixed-buffer Policy (MLP / PyTorch GRUCell inference) and SysID (16-bit PRBS and linear/log chirps); the 1 kHz control template logs excitation at 500 Hz without driving motors | [Policy](User_File/Middleware/Algorithm/Policy) · [SysID](User_File/Middleware/Algorithm/SysID) · [Weight exporter](tools/export_policy_weights.py) |
| **Math and utilities** | Basic math, complex numbers, fixed-size matrices, quaternions, slew limiting, finite-state machines, queues, and pulse frequency division | [Algorithm](User_File/Middleware/Algorithm) |
| **Application control** | SpinMode (gimbal/chassis coordinate transforms and spin-speed feedforward) and PowerControl (chassis power limiting and RLS identification) | [SpinMode](User_File/Application/SpinMode) · [PowerControl](User_File/Application/PowerControl) · [System & apps](docs/modules/system_and_apps.md) |
| **Storage and export** | Parameters, crashes, A/B recordings, events, and snapshots on W25Q64JV, and stop-mode read-only Virtual FAT16 export | [Storage](User_File/System/Storage) · [Waveforms](tools/parse_blackbox.py) · [Events](tools/parse_events.py) |
| **System and debugging** | Initialization, critical sections, callback dispatch, microsecond timestamps, health snapshots, DWT timing and observed maxima, CmBacktrace, embedded-cli, and EricTool over USB or UART | [System](User_File/System) · [EricTool](User_File/Device/Peripheral/EricTool) |

## Hardware and Real-Time Design

**Timing and snapshots** — In C and C++, use `SYS_Timestamp_Get_Microsecond()` for current time and `SYS_Atomic_Copy_Bytes` for short copies into an existing buffer. C++ also provides `SYS_Control.Get_Cycle_Start_us()` for the control tick’s start time and `SYS_Atomic_Copy` for small trivially copyable values. [Usage limits and legacy APIs](docs/modules/system_and_apps.md#timestamp-统一使用-64-位整数微秒)

### 1. STM32H7 Memory and DMA Layout

The default CherryUSB build uses 28,352 B of the dedicated 64 KiB DMA region. See the [allocation breakdown](docs/architecture/memory_dma_rtos.md#ram_dma-还剩多少哪些缓冲可以精简) for per-module usage and potential savings.

[h7_memory.ld](User_Config/Linker/h7_memory.ld) and the MPU configuration define the memory layout. The FreeRTOS `heap_5` defaults to 64 KiB, with 48 KiB in DTCMRAM and 16 KiB in RAM_D1. Set `H7_FREERTOS_DTCM_HEAP_SIZE` to adjust the DTCMRAM share.

| Region | Start Address | Size | Use and Constraints |
| :--- | :--- | :--- | :--- |
| `DTCMRAM` | `0x20000000` | 128 KiB | General data, stacks, and part of the FreeRTOS heap. DMA1 and DMA2 cannot access it directly. |
| `RAM_DMA` | `0x24000000` | 64 KiB | `.dma_buffer` with 32-byte alignment. The MPU marks this region shareable and non-cacheable, so manual D-cache maintenance is unnecessary. |
| `RAM_D1` | `0x24010000` | 256 KiB | `.ram_d1_data` and part of the FreeRTOS heap. |
| `RAM_D2` / `RAM_D3` | `0x30000000` / `0x38000000` | 32 / 16 KiB | The first 4 KiB of `RAM_D3` hold `.noinit_crash`. Check which banks the DMA controller can reach before assigning buffers. |

### 2. NVIC Preemption Priorities

Lower numbers take precedence. Each interrupt below has subpriority `0`. See [H7_BSP.ioc](H7_BSP.ioc) for the configuration.

| Preemption Priority | Interrupts | Role |
| :--- | :--- | :--- |
| **5** | `TIM4`, `TIM5` | 1 kHz control task wakeup and 1 MHz hardware timestamp timebase |
| **6** | `SPI2`, `DMA1_Stream0/1`, `EXTI15_10` | BMI088 gyroscope and accelerometer interrupts and high-rate SPI DMA capture |
| **7** | `FDCAN1/2/3` (IT0 / IT1) | CAN transmit and receive for motors and peripherals |
| **8** | `TIM7`, `TIM8_UP_TIM13` | Auxiliary timing and peripheral control |
| **9** | `USART1/2/3/6/10`, `UART5/7`, remaining `DMA1/2` streams | UART DMA communication and telemetry |
| **10** | `OCTOSPI2`, `MDMA`, `DMA2_Stream5` | External flash and ADC sampling |
| **11** | `OTG_HS` | USB device communication |

### 3. System Health and Status Indicators

[Status_Task.cpp](User_File/Task/Status_Task.cpp) updates `SYS_Health` (`ABI_Version = 6`) every **50 ms (20 Hz)** with initialization errors, IMU and flash health, supply voltage, and registered device status. The default undervoltage threshold is `SYS_HEALTH_MIN_POWER_V = 18.0f`. Check `ABI_Size`, confirm `Sequence` and `Sequence_End` are equal and even, and verify that `Sequence` is unchanged across the read.

| System State (`Overall_State`) | WS2812 LED | Buzzer | Typical Reasons (`Reason`) |
| :--- | :--- | :--- | :--- |
| `HEALTH_OK` | Solid green | Silent | Supply voltage is normal, required devices are online, and no warnings are active. |
| `HEALTH_STARTING` / `HEALTH_UNINIT` | Blinking cyan | Silent | Waiting for the first frame during the 1 s startup window, or a peripheral has yet to initialize. |
| `HEALTH_WARN` | Blinking blue | Silent | Recoverable IMU issue, or an optional device is offline or faulty. A warning alone leaves motion permission intact. |
| `HEALTH_OFFLINE` | Slow blinking yellow | Brief 800 Hz tone on entry | A required device missed the startup window (`NO_DATA`) or timed out (`STALE`). |
| `HEALTH_FAULT` | Fast blinking red | 50 ms burst at 2400 Hz once per second | Hardware initialization failure (`INIT_FAILED`), undervoltage, a motor fault, or a timestamp anomaly. |

- **Mute for debugging** — Set `SYS_Health_Buzzer_Mute` to `1` in Ozone or GDB, or call `Sys_Health_Set_Buzzer_Mute(true)`. The LED and safety decision continue running independently.
- **Telemetry channels** — Both `EricTool_USB` and `EricTool_UART` accept arrays of float pointers via `Set_Data(channels, count)` (for example, `&SYS_Health.Power_Voltage_V`). Default USB channels stream BMI088 yaw, pitch, and roll in radians, refreshing at most once every 5 ms.

### 4. FreeRTOS Task Responsibilities

FreeRTOS creates the application tasks with the priorities and stack sizes set in CubeMX under `FREERTOS.Tasks01`. See [H7_BSP.ioc](H7_BSP.ioc) and [freertos.c](Core/Src/freertos.c).

| Task | CMSIS Priority | Stack Size | Responsibility |
| :--- | :--- | ---: | :--- |
| [`BMI088Task`](User_File/Task/BMI088_Task.cpp) | `osPriorityHigh2` (42) | 8 KiB | Responds to SPI/FIFO events, processes gyro samples, runs VQF attitude estimation, and updates IMU health diagnostics and Euler telemetry |
| [`ControlTask`](User_File/Task/Control_Task.cpp) | `osPriorityHigh1` (41) | 8 KiB | Wakes from TIM4 at 1 kHz, checks system safety, records DWT timing and blackbox samples, and provides control and disable hooks |
| [`CanTxTask`](User_File/Task/Can_Tx_Task.cpp) | `osPriorityHigh` (40) | 4 KiB | Handles asynchronous queues, periodic frames, and recovery on all three CAN buses, with event-driven wakeups and a 1 ms retry timeout |
| [`TransportTask`](User_File/Task/Transport_Task.cpp) | `osPriorityNormal` (24) | 8 KiB | Starts the USB stack, services CDC1 and RTT commands, and streams telemetry through EricTool |
| [`TIM_1ms_Task`](User_File/Task/TIM_1ms_Task.cpp) | `osPriorityLow` (8) | 4 KiB | Dispatches background callbacks for flash timeouts, keys, UART recovery, SPI service, ADC, LEDs, and 128 ms BMI088 heater control |
| [`StatusTask`](User_File/Task/Status_Task.cpp) | `osPriorityLow` (8) | 2 KiB | Publishes health at 20 Hz, monitors fault transitions and drives the LED and buzzer |
| [`InsTask`](User_File/Task/Ins_Task.cpp) | `osPriorityLow` (8) | 1 KiB | Reserved inertial navigation extension that currently blocks while waiting for application events |
| [`StorageTask`](User_File/Task/Storage_Task.cpp) | `osPriorityLow` (8) | 4 KiB | Handles parameters, crash archives, A/B recordings, events, snapshots and stop-mode MSC export |

## Development Conventions

- **C with Classes** — Project-owned embedded firmware may use classes, member functions, and the existing fixed-size math templates. **Do not use** `auto`, lambdas, `std::initializer_list`, range-based `for` loops, `enum class`, `static_cast`, or `reinterpret_cast`. Keep reserved double-underscore identifiers out of new code, pass scalars by value, and use `fabsf()` and `sqrtf()` in single-precision paths.
- **Concurrency and critical sections** — Use `SYS_Enter_Critical()` and `SYS_Exit_Critical(primask)` from [sys_critical.h](User_File/System/Critical/sys_critical.h). Keep critical sections short and keep RTOS calls and lengthy protocol processing outside them.
- **Validation** — Validate inputs at public API entry points and check final actuator outputs. Avoid duplicate checks in private `static` functions and 1–2 kHz paths. Expose errors such as division by zero instead of silently returning the input.
- **Using CAN** — Use `CAN_Tx_Perform()` for periodic targets, `CAN_Tx_Submit()` for ordinary management commands and `CAN_Tx_SubmitMotion()` for one-time motion or enable commands. The [five transmit functions](docs/modules/bsp.md) also cover timestamped targets and all-zero stop frames. Multiple receive callbacks can share a `(FDCAN, ID)` key. The callback table defaults to `MAX_CAN_CALLBACKS = 32`.
- **Adding a module** — Add sources in the appropriate layer, bind resources in `Init()`, and register the source and include paths in the root [CMakeLists.txt](CMakeLists.txt). User code builds with `-Wextra -Wdouble-promotion -Wshadow`. Check the DMA section and NVIC priority when routing a new peripheral.

## Documentation and References

- Developer manual — [CAT_BSP documentation hub](docs/index.md) · [Memory, DMA & RTOS](docs/architecture/memory_dma_rtos.md) · [Getting started & porting](docs/guides/getting_started_and_porting.md)
- Motor drivers — [DJI motor driver](User_File/Device/Peripheral/Motor/DJImotor/dji_motor.md) · [Damiao motor driver](User_File/Device/Peripheral/Motor/DMmotor/dm_motor.md)
- Release history — [CHANGELOG.md](CHANGELOG.md)
- ST application notes — AN4891 (STM32H7 system architecture and performance) and AN4839 (STM32F7/H7 level 1 cache)

## License and Acknowledgments

Original CAT_BSP code copyrighted by MermaidFAR is available under the [MIT License](LICENSE), which permits use, modification, distribution, and commercial use when copyright and license notices are preserved. STM32 HAL, CMSIS, FreeRTOS, SEGGER, and components under `Third_Party/` retain their respective upstream licenses: [FlashDB](Third_Party/FlashDB/LICENSE) (Apache-2.0), [CmBacktrace](Third_Party/CmBacktrace/LICENSE) (MIT), [CherryUSB](Third_Party/CherryUSB/LICENSE) (Apache-2.0), and [embedded-cli](Third_Party/embedded-cli/LICENSE) (MIT).

- Thanks to **Kylin-6** for contributing the Damiao motor driver, the initial usage guide, and the original DJI motor driver ([PR #4](https://github.com/MermaidFAR/H7_BSP/pull/4) and [PR #5](https://github.com/MermaidFAR/H7_BSP/pull/5)).
- Some drivers draw on the [Damiao MC02 BSP](https://github.com/yssickjgd/damiao_mc02_bsp). The UART implementation follows the organization of `drv_uart` from SCUT-Robotlab/Damiao. Thanks to the projects and their authors.

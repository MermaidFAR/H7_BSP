# 更新日志

本文件按日期记录 H7_BSP 的主要架构演进、关键修复与验证进展。历史条目保留对应阶段的工程快照，现行行为以较新条目和源码为准。

## 2027-01-02

### 系统公共接口与终端诊断

- C 与 C++ 的当前时间读法统一为 `SYS_Timestamp_Get_Microsecond()`，保留兼容的 C++ 包装。区分控制周期起点与调用时刻。
- 共享标量和有界缓冲区统一使用快照复制接口。矩阵和四元数仅在临界区内复制分量。健康快照保留 ABI 和发布序号校验。
- 二阶陷波与低通共用直接 I 型 Biquad 递推，独立保存系数和历史状态。原有初始化与周期接口保持可用。
- CLI 增加只读 `motor list [页码]`，使用 `CAT_BSP> ` 提示符。补充 [DMA 按模块用量](docs/architecture/memory_dma_rtos.md)及[终端使用步骤](docs/modules/system_and_apps.md)。
- 补齐八个任务入口的触发、分工和扩展说明。[本机 CLI 演示](docs/modules/system_and_apps.md#在本机演示-cli)可在 Linux 上重放电机超时、查询上次事件并导出模拟快照。
- CLI 以无颜色的 UTF-8 边框显示列表和详情。`event fault previous` 按运行编号和触发时刻关联 `HEALTH_STOP` 快照。串口显示格式有变，日志存储格式不变。
- 快照等多字段列表逐列分隔。CLI 只保存列宽，按需生成框线，参数直接写入发送区。命令表和帮助共用只读数据，CDC1、RTT 分别原位分词。

### BB02 双区录波、独立快照和 EV02 事件

- 主电源稳定后自动开始，支持手动开始。每次有效运行切换波形和事件区，启动事件独立记录，健康许可撤销或手动触发时按窗口保存快照。
- 16 通道支持按变量类型变长记录和通道分频。增加 `SYS_Event.Info/Warn/Error` 短文本接口，保留数值接口。CLI 支持查看上一轮和快照，USB 导出运行目录、波形与事件，详见[使用说明](docs/modules/system_and_apps.md)。
- 片外参数和崩溃区域保持原址。固件直接使用 A/B 布局，首次运行按区回收旧波形，无需手动格式化。工具继续读取 BB01 和 EV01。

### 控制周期与用户任务

- 六个应用任务保留初始化与业务扩展位置。控制任务通过 `SYS_Control.Begin()`、`Is_Safe()`、`Get_Cycle_Start_us()` 和 `End()` 使用统一的周期服务，健康与导出联锁由安全服务管理。
- 黑匣子支持多任务发布 `SYS_Blackbox.Set_Value(ch, value)` 和静态变量绑定 `Register(ch, &value)`。通道 2～15 在控制任务统一采样，后台批量打包。
- 系统辨识独立为 `SYS_SysID`，控制任务负责推进激励。原 CLI 步进接口由控制服务接管。可用 `-DH7_ENABLE_CLI=OFF` 裁剪调试命令行。
- 复用绝对周期等待，分离健康指示、存储和通信服务。板载与应用回调集中在 `TIM_1ms_Task.cpp` 的同一张周期表，支持按行调整、追加和停用。新增主机用例覆盖通道记录、应用直接辨识、停机与导出、周期回绕及存储服务。

## 2026-12-26

### 系统服务、存储与通信

- **OSPI / Flash 加固**：`bsp_ospi` 与 `Class_W25Q64JV` 增强写使能校验、超时恢复与 4 KiB 独占扇区擦除。
- **第三方组件与系统能力**：引入 `FlashDB`、`CmBacktrace`、`CherryUSB` 与 `embedded-cli`（位于 `Third_Party/`）；接入 DWT 执行时间统计（`System/Profile`）、`RAM_D3` 崩溃记录与 CmBacktrace 接力（`System/Fault`）、FlashDB KVDB 参数表与 500 Hz 黑匣子（`System/Storage`）、CherryUSB 复合设备（双 CDC + WinUSB + 停机只读 Virtual FAT16 MSC，可经 `-DH7_USB_USE_CHERRYUSB=OFF` 切回 ST 单 CDC）以及 `embedded-cli` 九组调试命令（`System/CLI`）。
- **整车健康升级**：`SYS_Health` 升级至 `ABI_Version = 5`，纳入 8 个 DWT 计时槽及崩溃归档状态字段。

### 算法、工具与测试

- **端侧策略与系统辨识**：新增零堆定长 `Class_Policy_MLP` / `Class_Policy_GRU`（`Algorithm/Policy`）与 16 位 PRBS / 线性对数扫频 `Class_SysID_Excitation`（`Algorithm/SysID`），补充 [export_policy_weights.py](tools/export_policy_weights.py) 与 [parse_blackbox.py](tools/parse_blackbox.py)。
- **主机回归**：新增 `Tests/Storage`、`Tests/VirtualFAT` 与 `Tests/CLI` 主机回归测试，并同步算法与系统 HIL 基准测试。

## 2026-12-13

### 优化控制与求解器

- **双路线 MPC 与对偶有效集 QP**：`Class_MPC` 扩展二阶锥约束（`L2` 球与摩擦锥，Conic-TinyMPC）；新增短时域凝聚式 `Class_MPC_DAQP` 与双精度对偶有效集二次规划求解器 `Class_QP_DAQP`（`Algorithm/QP`），均保持零堆分配与外部初始化工作区支持。
- **测试与调试配置**：补充 Conic-TinyMPC、DAQP QP 与凝聚 MPC 主机回归及长尾基准测试；调整 Ozone 工程 [H7_BSP.jdebug](H7_BSP.jdebug) 的 HSS 采样速率配置。

## 2026-12-07

### 文档与代码注释

- 补全全部数学与控制算法模块的 Doxygen LaTeX 公式注释。
- 统一梳理开发者手册与架构图集表述，移除冗余防御性措辞。

## 2026-12-02

### 架构与可靠性修复

- **启动段初始化与 USB 安全路径**：在 [startup_stm32h723xx.s](startup_stm32h723xx.s) 启动流程中清零 `.dma_buffer` 与 `.ram_d1_data`（`NOLOAD` 段），并在 `System_Init()` 中显式调用 `USB_Init(nullptr)`、`USB_Init()` 内临界区清零 `USB0_Manage_Object`，消除冷上电首次 USB 下行触发野函数指针跳转的风险；`CDC_Transmit_HS` 在 `NVIC_DisableIRQ` 后补充 `__DSB(); __ISB();` 屏障。
- **浮点有效性策略修复**：`Basic_Math_Is_Invalid_Float()` 改为仅拒收 NaN / Inf，允许合法次正规有限数通过，解决 GM6020 停转衰减至次正规不动点后速度 PID 永久锁死及 M3508/M2006 停转期间 102 ms 丢控问题；同步消除 `Basic_Math_Endian_Reverse_16/32` 的有符号移位与严格别名 UB。
- **实时与健康状态机修复**：
  - `Class_BMI088_Gyro` 在 FIFO 溢出消除后解除 `FIFO_Overrun_Latched` 锁存，SPI 恢复时重置陀螺仪 FIFO 请求状态，姿态解算输出改用短临界区发布，并移除冗余 GPIO 初始化与文件静态计数器。
  - `Class_Key::Init()` 同步初始化 `Now_GPIO_State` 与初始状态，消除上电虚假按键边沿。
  - `TIM1msTask` 增加 `osDelayUntil` 超期重排钳位，避免低优任务晚点后突发连发。
  - `Sys_Health` 电机在线/离线计数对齐滞回发布状态，并在恢复滞回中要求观测到更新鲜的有效样本时间戳，消除单帧抖动在长超时窗口内误放行运动的问题。
  - `bsp_uart` 重启 `ReceiveToIdle_DMA` 与禁用半满中断补齐短临界区保护；`bsp_ospi` 抽取 `OSPI_Get_Manage_Object()`；`bsp_adc` 保存每通道采样点数用于 DMA 异常恢复；`bsp_ws2812` 与 `EricTool` 补齐临界区与空指针防护；`Class_DMMotor::SetPositionSpeed` 反向安装时保持速度限幅非负；`Class_W25Q64JV` 修正 `Set_Block_Erased_32K/64K` 命名并统一返回 `bool`；补齐 `FSM`、`Queue`、`DOB`、`Quaternion`、`Slope` 边界防护并清理 `EKF` 冗余矩阵成员。

### 文档与回归资产

- 接入 [docs/index.md](docs/index.md) 开发者手册与离线架构浏览器 [Assets/Architecture/CAT_BSP_Architecture.html](Assets/Architecture/CAT_BSP_Architecture.html)，同步 README 示例与构建内存占用表。
- 将 `Tests/` 主机回归测试套件纳入 Git 版本管理，并补充冷启动 USB、DJI 次正规停转、DM 反向速度限幅及健康滞回回归用例。

## 2026-10～12

### 框架演进摘要

- 姿态解算全面迁移至 VQF，移除硬编码标定，支持独立校准参数（`Set_Calibration`）与自定义安装旋转（`Set_Mount_Rotation`），并保留六轴原始航向输出。
- 新增 `LQR`、`CBF`（标量解析 + QP）、稀疏 Riccati + 有界 ADMM `MPC`、一/二阶独立 `ESO`、线性 `ADRC` 与变步长 `Alpha-Beta` 滤波器；`PowerControl` 接入定向遗忘 `RLS` 在线辨识。
- 完善 `Sys_Health` ABI v4、回调式电机健康注册、CAN 运动安全门控与过期槽清理、SPI/DMA 独立恢复封装与 OSPI 异常恢复。
- 补充 [LICENSE](LICENSE)（MIT）、英文版 [README.en.md](README.en.md) 以及 `docs/` 中文开发者手册与离线架构图集生成/校验工具。

## 2026-09-27

### 修复与调整

- Pulse 周期调度改为固定回调表；ADC 初始化检查参数、校准与 DMA 启动结果，并通过 `System_Get_Init_Errors()` 报告 ADC1 失败。BMI088 初始化失败后不启动 FIFO，也不进入姿态计算。
- DJI 电机拒绝越界编码器反馈，控制输出为非有限值时清零；WS2812 首次写入后仅在颜色变化时重新发送，SPI 发送失败保留待重试状态。
- W25Q64JV 忙超时改为以本次传输起点计时；BMI088 陀螺仪 FIFO 批次时间戳以实际批次最后一帧为锚点，跨批次仅用 1 µs 保持顺序。
- 三路 FDCAN 均启用硬件自动重发。接口说明见 [总线模块手册](docs/modules/bsp.md)。

### 验证范围

- ADC、初始化、DJI 健康边界、WS2812 和 FIFO 时间戳均补充主机回归。CAN1↔CAN2 双节点对照验证开启自动重发后周期帧接收缺口消失；CAN3 对端联调后续按实机配置补测。

## 2026-09-25

### 框架边界修复

- BMI088 修正复位寄存器地址与零值配置处理；加速度计、陀螺仪和 Flash 初始化改为有界失败，系统以错误位暴露结果。
- 达妙非法模式应答与运动反馈隔离；CAN 接收限制为标准 Classic 数据帧并按实际 DLC 解码；USB CDC 重枚举后使用实际接收缓冲，异步发送保留独立缓冲且忙时不覆盖在途数据。
- OSPI 底层提交失败向上返回 HAL 状态，W25Q64JV 在错误链上停止后续操作。相关主机回归及 Debug 构建通过。

## 2026-09-17～23

### 框架能力

- 新增 One Euro、Sugeno 模糊推理、DOB、SMC、单轴三阶 S 曲线轨迹、多项式拟合微分以及轻量设备健康快照；补充小陀螺三模式计算接口。
- 收口 PID 死区和积分边界、KF 缺测、UART DMA 发送缓冲寿命、EricTool 解析与命令提交失败路径。

## 2026-06-01

### 修复

- **FDCAN2 Message RAM 重叠**：CubeMX 生成的 `fdcan.c` 中 `hfdcan2.Init.MessageRAMOffset` 原为 `0`，与 FDCAN1 重叠导致双路收发互相覆写。按三等分调整为 `FDCAN1 = 0`、`FDCAN2 = 853`、`FDCAN3 = 1706`。
- **`BSP_CAN_SendMsg()` 入参保护**：补齐 `len == 0 || data == NULL || hfdcan == NULL` 校验，避免 `CanTxTask` 空转发送 `DLC=0` 空帧。
- **`CanTxTask` 固定周期修复**：将 `xLastWakeTime` 移至循环外初始化，恢复固定 1 ms 周期节拍。

### 新增

- **UART BSP 抽象**（`User_File/BSP/UART/bsp_uart.cpp/.h`）：接管具备 RX DMA 的 7 路串口（USART1/2/3/6/10、UART5/7），采用 `HAL_UARTEx_ReceiveToIdle_DMA` + IDLE 中断双 512 B 缓冲；管理对象放入 32 字节对齐的 `.dma_buffer`；UART5 无 TX DMA 时自动回退阻塞发送；抽取 `UART_Get_Manage_Object()` 并使用 `extern "C"` 覆写 HAL 弱回调。

## 2026-05-18

### 新增与定位

- 新增 `.clang-format`（`ColumnLimit: 0`）。
- 规划并实现 `bsp_can` 周期槽（`Tx_Msg_Buffer[3]`）与 `CanTxTask` 周期 + 异步双通道发送框架。
- 定位 `FDCAN2` 在 CubeMX 中未分配 TX/RX FIFO 与 NVIC 中断的问题（已于 2026-06-01 一并配置并修复 Message RAM 重叠）。

## 2026-05-16

### 初始任务框架与 C/C++ 边界收口

- 补齐 `Transport_Task.cpp`、`Can_Tx_Task.cpp`、`Status_Task.cpp` 强实现及 `user_task.h` 声明，并接入根 `CMakeLists.txt`；将 `Core/Src/freertos.c` 中的 `status_task()` 默认入口改为弱符号。
- 统一 `System_Init()`、HAL 弱回调与任务入口的 C ABI 边界；CAN 发送锁迁移至 CMSIS-RTOS V2 并在任务创建前由 `BSP_CAN_ConfigInit()` 初始化。
- 确立 `DTCMRAM` / `RAM_D1`（MPU non-cacheable `.dma_buffer`）内存分区、`User_Config/FreeRTOS_Patch/port_patched.c` 补丁替换、`configCHECK_FOR_STACK_OVERFLOW` 检查及 `BMI088` EXTI + SPI DMA 数据链路。
- 修复 SPI5 全双工完成回调 Tx 长度误用，将 `init_finished` 改为 `volatile bool`；初版 Debug 构建通过（FLASH 150.6 KB / 14.36%，DTCMRAM 104.0 KB / 79.32%）。

## 2026-04-10 之前

### 初始工程基础

- CubeMX 生成 STM32H723 外设初始化与 CMake + Ninja 构建结构。
- 引入基础数学/滤波/PID/FSM/Kalman/EKF 算法雏形、SPI/ADC/BMI088/Power 初版驱动，以及 SystemView、SEGGER RTT、USB Device、FreeRTOS、CMSIS-DSP 依赖。

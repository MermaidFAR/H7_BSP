# 从上电到任务调度

CAT_BSP 在 STM32H723VGT6 上运行。上电时，系统初始化负责装配总线、器件与回调，内核负责创建和调度线程。运行时，中断接收硬件事件，任务承担解算、健康监控和发送工作。[主程序](../../Core/Src/main.c) 与 [任务创建代码](../../Core/Src/freertos.c) 给出了这两条路径的交接点。

![任务、器件、算法、系统与总线的源码模块及直接引用关系](../../Assets/Architecture/01_layered_module_dependency.svg)

## 五层职责与模块清单

下表按源码目录列出六组。架构图把任务与应用放在同一层，因此共有五条泳道。底部的 STM32 HAL 为外设提供寄存器访问，FreeRTOS 通过 CMSIS-RTOS v2 提供线程、标志、队列和时基，二者构成底层运行环境。

| 源码组 | 模块数 | 组成与责任 |
| --- | ---: | --- |
| Application | 2 | `PowerControl` 计算功率分配，`SpinMode` 处理旋转速度与坐标变换。应用拥有配置和目标，业务入口决定何时调用。 |
| Task | 9 | 八个线程入口为 `BMI088_Task`、`Can_Tx_Task`、`Control_Task`、`Ins_Task`、`Status_Task`、`Storage_Task`、`TIM1msTask` 和 `Transport_Task`。其中 `TIM1msTask` 定义在 `TIM_1ms_Task.cpp`，线程名为 `TIM_1ms_Task`。`user_task.h` 汇总入口声明，在图中单列为一个节点。 |
| Device | 10 | 板载模块为 `BMI088`、`Buzzer`、`Key`、`Power`、`W25Q64JV` 和 `WS2812`。外接模块为 `EricTool`、`DJImotor`、`DMmotor` 和 `QDrive`。各器件驱动拥有协议状态，并选择合适的总线接口。 |
| Middleware/Algorithm | 30 | 控制与安全滤波包含 ADRC、CBF、DOB、ESO、Fuzzy、LQR、MPC、PID、SMC。估计与滤波包含 AlphaBeta、EKF、Frequency、IIR、Kalman、OneEuro、Polynomial、VQF、RLS。轨迹、策略与辨识包含 Trajectory、Slope、Policy、SysID。数学与容器包含 Basic、Complex、FSM、Matrix、Pulse、QP、Quaternion、Queue。[算法参考](../modules/algorithms.md) 逐项列出头文件与使用条件。 |
| System | 12 | `Control` 管理控制周期与辨识，`Transport` 调度遥测，`CLI` 处理命令，`Profile` 统计耗时，`Fault` 捕获异常，`Storage` 管理参数、双区日志、独立快照和导出。`Init` 装配资源，`IMU` 设置惯性测量参数，`Callback` 路由硬件事件，`Health` 发布整车状态并统一处理运动许可，`Timestamp` 与 `Critical` 提供统一的微秒时间、临界区和有界快照复制。 |
| BSP | 6 | `ADC`、`CAN`、`OSPI`、`SPI`、`UART` 和 `USB` 包装外设访问，并在相应硬件事件中处理收发所有权。[总线参考](../modules/bsp.md) 说明缓冲区何时可以复用。 |

### 如何阅读源码依赖边

生成器归并当前工作树中的源码模块。某模块的源文件或头文件通过引号包含另一个模块的头文件，即可形成一条有向边。同一模块对有多处包含时合并计数，每个引用位置仍保存在 JSON 的 `evidence` 字段；精确模块数与边数以自动生成的清单为准。这个计数描述编译期可见的直接引用，线程标志、函数指针和 HAL 回调的运行方向需要结合实现阅读。[架构清单](../../Assets/Architecture/architecture_manifest.json)

| 典型引用关系 | 源码反映的原因 |
| --- | --- |
| 器件与系统服务双向引用 | 器件使用时间戳、临界区或健康探针；系统初始化负责装配器件，健康服务主动读取器件状态。 |
| BSP 引用系统服务 | 例如 `BSP/SPI`、`BSP/UART` 同时引用 `System/Critical` 和 `System/Timestamp`，前者保护共享状态与 DMA 重启，后者判断超时。 |
| `System/Init` 装配器件，`Task/TIM_1ms_Task` 配置周期回调 | 新增板载器件时优先审查初始化入口；增加周期维护时应核对分发表与单次回调耗时。 |
| 公共基础头（`Basic`、`Timestamp`、`Critical`）被多层级广泛引用 | 改动这些公共头文件会影响多个层级，核对实际引用者可以缩小回归检查范围。 |

在[离线架构浏览器](../../Assets/Architecture/CAT_BSP_Architecture.html)中选择一个模块，可以分别检查它的上游引用者和直接依赖。

## 启动顺序决定回调何时可以工作

`main()` 最先设置 MPU，再启用指令与数据缓存，随后调用 `HAL_Init()`、配置时钟并初始化外设。这个次序让 AXI SRAM 中的 DMA 窗口在数据缓存启用前就获得正确属性。外设寄存器准备好后，`System_Init()` 才能注册板级回调并访问器件。

```mermaid
graph TD
    A["MPU_Config 设置 DMA 区域属性"] --> B["SCB_EnableICache 和 SCB_EnableDCache 打开缓存"]
    B --> C["HAL_Init，配置系统与外设时钟"]
    C --> D["MX 系列入口配置总线、GPIO、DMA、定时器和 ADC"]
    D --> E["System_Init 配置时间戳、设备及应用回调"]
    E --> F{"BMI088 已完成初始化？"}
    F -->|是| G["启动陀螺仪 FIFO 采集"]
    F -->|否| H["保留错误位，继续启动"]
    G --> I["置位 init_finished"]
    H --> I
    I --> J["osKernelInitialize 建立内核及 heap_5 区域"]
    J --> K["MX_FREERTOS_Init 先调用 BSP_CAN_ConfigInit，再创建八个线程"]
    K --> L{"八个线程句柄均有效？"}
    L -->|是| M["osKernelStart 开始调度"]
    L -->|否| N["进入 Error_Handler"]
```

`System_Init()` 清空初始化标志和错误掩码，配置 SystemView、TIM5 时间戳、串口、SPI、OSPI 以及板载器件。它在初始化 BMI088 前调用 `System_IMU_Configure()`，随后记录 IMU、Flash 和 ADC 初始化失败的相应错误位。只有 BMI088 初始化成功才启动陀螺仪 FIFO。函数最后置位 `init_finished`，表明初始化流程已结束。设备是否成功还要查看 `System_Get_Init_Errors()`。具体顺序可查[系统初始化实现](../../User_File/System/Init/sys_init.cpp)。

TIM4 和 TIM5 在器件初始化期间已经启动。[回调分发](../../User_File/System/Callback/callback.cpp)中的定时和 EXTI 分支先检查 `init_finished`。即使初始化完成，TIM4 回调仍须看到有效的 `ControlTaskHandle` 才能置线程标志，避免任务句柄创建前发出通知。SPI 和 OSPI 有各自的实例路由与事务状态，扩展回调时应逐条核对入口。

## 调度后，区分已接通的路径与业务预留入口

![NVIC 抢占优先级、异步通道和八个任务](../../Assets/Architecture/02_rtos_isr_dataflow.svg)

**采集与遥测。** SPI2 回调把陀螺仪样本入队并设置线程标志。[BMI088Task](../../User_File/Task/BMI088_Task.cpp) 按标志处理续传，逐个取出样本并解算姿态。每批结束时尝试发布健康计数和欧拉角，[驱动](../../User_File/Device/Onboard/BMI088/bsp_bmi088.cpp) 要求两次发布至少间隔 5 ms。[TransportTask](../../User_File/Task/Transport_Task.cpp) 处理命令，按 `eric.div_ticks` 指定的循环次数发送遥测。连续两次发送可能读到同一批姿态数据。

**控制与发送。** TIM4 每毫秒唤醒 ControlTask。模板在 `SYS_Control.Begin()` 检查运动许可，在 `SYS_Control.End()` 同步采样和统计耗时。应用在 `Is_Safe()` 为真时计算并提交控制量，在停机分支复位控制器并提交设备失能指令。CanTxTask 独立维护三路总线的队列与周期帧。`TIM_1ms_Task` 按内核节拍分发后台外设回调。InsTask 当前等待扩展事件。

**健康与存储。** StatusTask 每 50 ms 更新整车快照，记录主电源连续正常的首个和最近一次采样时间，观察设备状态变化，在健康许可撤销时请求故障快照。StorageTask 根据[运行条件](../../User_File/System/Storage/sys_recording.cpp)决定是否开启新一轮记录并切换 A/B 区，同时负责参数、波形、事件、快照和崩溃归档。默认配置下，TransportTask 处理 `msc` 命令，StorageTask 在[导出期间](../../User_File/System/Storage/sys_virtual_fat.cpp)持有读锁并响应 U 盘读取。

八个线程的触发源、入口与栈字节数见[内存与实时调度](memory_dma_rtos.md)，各业务入口的接入约束见[系统与应用](../modules/system_and_apps.md)。

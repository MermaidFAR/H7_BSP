# STM32H7 的内存布局、DMA 缓冲与实时调度

在 DM-MC02 上，CPU 能读写的地址不一定能交给 DMA1 或 DMA2。排查“调试器看见数据，但外设收不到”时，先从链接映射确认缓冲区地址，再看该地址的 MPU 属性，最后检查传输完成前谁有权改写它。下面的图将这三类问题放回同一张内存图中。[链接脚本](../../User_Config/Linker/h7_memory.ld) · [MPU 配置](../../Core/Src/main.c)

![STM32H723 各内存区、DMA 与缓存约束、分段堆和链接占用](../../Assets/Architecture/03_h7_memory_dma_map.svg)

## 从地址和段名确认数据落点

下表列出链接脚本中全部七个区域。容量按 1024 字节折算为 KiB，权限列沿用 GNU ld 的 MEMORY 标记；运行时 MPU 的缓存和执行属性另由启动代码配置。

| 区域 | 起始地址 | 容量 | 链接权限 | 当前脚本如何使用 |
| --- | --- | ---: | --- | --- |
| DTCMRAM | `0x20000000` | 128 KiB | `xrw` | `.data`、`.tdata`、`.tbss`、`.bss` 和 `._user_heap_stack` 在此运行。主栈顶取区域末端。 |
| RAM_DMA | `0x24000000` | 64 KiB | `rw` | `.dma_buffer` 及其输入子段专供需要一致访问的缓冲和管理对象。 |
| RAM_D1 | `0x24010000` | 256 KiB | `xrw` | `.ram_d1_data` 收纳普通 AXI SRAM 数据，本工程在此保留一部分内核堆。 |
| RAM_D2 | `0x30000000` | 32 KiB | `xrw` | 脚本声明该区域，当前没有输出段显式放入。 |
| RAM_D3 | `0x38000000` | 16 KiB | `xrw` | 起始 4 KiB 为 `.noinit_crash`，复位时不清零。 |
| ITCMRAM | `0x00000000` | 64 KiB | `xrw` | 当前链接脚本没有在此放置代码或数据。 |
| FLASH | `0x08000000` | 1024 KiB | `rx` | 保存中断向量、代码、只读数据、展开信息与初始化数组，也保存 `.data`、`.tdata` 的加载镜像。 |

启动代码先配置 MPU，再开启指令缓存与数据缓存。Region 0 从 `0x24000000` 起覆盖 64 KiB，配置为可共享、不可缓存、不可缓冲且禁止取指。启动汇编 [startup_stm32h723xx.s](../../startup_stm32h723xx.s) 在进入 `__libc_init_array` 与 `main` 之前清零 `.bss`、`.dma_buffer` 和 `.ram_d1_data`，保留 `.noinit_crash` 供启动时校验。链接脚本末尾的第一条 `ASSERT` 固定此窗口的地址与长度，第二条要求 RAM_D1 的起始地址不早于窗口末端。调整 MPU 配置时仍要核对实际启动代码和 `.ioc`；链接器只检查自己的表达式。[链接脚本](../../User_Config/Linker/h7_memory.ld) · [MPU 启动配置](../../Core/Src/main.c) · [CubeMX 配置](../../H7_BSP.ioc)

## 给外设提交缓冲前核对地址、缓存与所有权

1. **先确定谁实际访问内存。** DMA1 和 DMA2 无法直接访问 DTCMRAM。普通全局数组往往进 `.bss`，主栈和部分任务栈也在 DTCM。函数内临时数组还有离开作用域后被覆盖的风险。将这些地址直接传给异步 DMA，可能只在特定堆布局或调用时序下失败。应复用对应总线管理对象的静态收发区。例如 SPI 发送先复制调用者的数据，再把管理对象内的发送缓冲交给 HAL。[SPI 实现](../../User_File/BSP/SPI/bsp_spi.cpp)
2. **让链接放置与 MPU 属性同时成立。** 新增长期使用的 DMA1/DMA2 缓冲，沿用已有驱动的 `.dma_buffer` 放置与 32 字节对齐，并在最终构建的 map 中核对它落入 `RAM_DMA`，同时核查移植后的 MPU 区域完整覆盖该地址段（Cortex-M7 的 D-Cache 行长为 32 字节）。避免缓存与外设视图不一致导致收到旧数据或发出未写回内容。[UART 缓冲定义](../../User_File/BSP/UART/bsp_uart.cpp) · [CMSIS 的缓存行定义](../../Drivers/CMSIS/Include/core_cm7.h)
3. **把完成回调视作交还缓冲的时刻。** 同一块在途发送缓冲应保留到完成或确认撤销。接收端按驱动的有效长度读取，并在复用前复制需要长期保留的数据。UART 的接收事件会切换缓冲后重新接收，回调期间能读到的数据不能当成长期不变的数组。[UART 接收事件与错误处理](../../User_File/BSP/UART/bsp_uart.cpp)
4. **移植时逐个检查 DMA 控制器。** RAM_D1 的普通缓存区适合 CPU 数据。若自行改成缓存式 DMA 缓冲，先验证该控制器能到达该内存域，设计覆盖完整缓存行的维护与所有权交接，再分别验证收发方向。RAM_D2、RAM_D3 和 ITCMRAM 在这份映射中没有分配 DMA 缓冲的实例。MPU 的不可缓存设置无法修复总线本身的不可达问题。[工程内存约定](../../README.md) · [链接脚本](../../User_Config/Linker/h7_memory.ld)

## RAM_DMA 还剩多少，哪些缓冲可以精简

以 DM-MC02 默认 CherryUSB 构建为例，链接器为 `RAM_DMA` 保留 65,536 B。`.dma_buffer` 使用 **28,352 B**，其中符号自身 28,200 B，32 B 对齐共补齐 152 B。剩余 **37,184 B** 位于不可缓存专用区内。核对占用时先看 [链接脚本](../../User_Config/Linker/h7_memory.ld) 的 `RAM_DMA` 与 `RAM_D1` 边界，再对照 `build/Release/H7_BSP.map` 中的 `.dma_buffer`。以下按对象起始地址到下一对象起始地址计入对齐，USB 一行合并相关符号。

| 模块 | 含对齐占用 | 可以从哪里节省 |
| --- | ---: | --- |
| UART | 11,200 B | 7 个管理对象各占 1,600 B。USART1、USART6 没有 RX/TX DMA，UART5 仅有 RX DMA。可以按方向检查固定数组，仍需保留轮询发送和回调管理。 |
| USB 与 EricTool | 7,584 B | CherryUSB 使用自己的端点缓冲，公共 `USB0_Manage_Object` 仍内嵌 ST 后端的双接收、单发送数组，各 512 B。 |
| SPI | 6,528 B | 6 个管理对象各占 1,088 B。本板初始化 SPI2 和 SPI6，后者用于 WS2812。 |
| OSPI | 2,176 B | 2 个管理对象各占 1,088 B。本板外部 Flash 使用 OSPI2。 |
| ADC | 864 B | 3 个管理对象各占 288 B。本板只初始化 ADC1。 |

**怎样理解 7,552 B 的优化空间。** 在临时 Release 构建中按 USB 后端裁掉三块 ST 数组后，占用降至 26,816 B。再按本板配置裁掉 ADC2/3、SPI1/3/4/5 和 OSPI1 对象后，降至 20,800 B。两项合计 7,552 B。切回 ST 单 CDC 时原有占用 22,336 B，仍需要 ST 的缓冲。UART 的潜在优化没有计入以上数字。各端点的异步传输必须持有有效缓冲直到完成，即使 USB 控制器的内部 DMA 已关闭。

**如何把容量交给通用 RAM。** 当前固件保留 64 KiB MPU 窗口和完整实例集。单独减少数组只增加专用区余量，`RAM_D1` 仍从 `0x24010000` 开始。若后续确有普通 RAM 压力，先完成板型裁剪及并发收发回归，再评估把窗口缩至 32 KiB，`RAM_D1` 起点移至 `0x24008000`，长度增至 288 KiB。未经裁剪的默认构建只有 4,416 B 余量，按上述两项裁剪后才有 11,968 B。必须同步核对 [CubeMX 配置](../../H7_BSP.ioc)、[MPU 区域](../../Core/Src/main.c)、链接脚本和越界断言，并复核两种 USB 后端、启动清零范围和实际缓存一致性。

核对入口包括[板载初始化](../../User_File/System/Init/sys_init.cpp)、[串口 DMA 配置](../../Core/Src/usart.c)、[USB 缓冲结构](../../User_File/BSP/USB/bsp_usb.h)和 [CherryUSB 端点](../../User_File/BSP/USB/bsp_usb_cherry.cpp)。

## 两块静态数组如何组成一个 RTOS 堆

`configTOTAL_HEAP_SIZE` 为 65536 字节。CMake 默认把 `H7_FREERTOS_DTCM_HEAP_SIZE` 设为 49152 字节，补丁将余下的 16384 字节放进 `.ram_d1_data.freertos_heap`。两块数组通过 `SYS_FreeRTOS_Heap_Regions` 按地址从低到高交给 `heap_5`，末项用空地址和零长度终止。这样可以让一部分内核对象使用 DTCM，同时为普通数据和主栈留出空间。区域间有地址间隔，单次申请仍须在一块足够大的连续空闲区内完成。[堆区域定义](../../User_Config/FreeRTOS_Patch/heap_regions_patched.c) · [构建参数](../../CMakeLists.txt)

`osKernelInitialize()` 通过 CMSIS 适配层设置这些堆区，之后 CAN 队列和线程才开始分配。补丁中的四条 `_Static_assert` 要求两块内存都非空，并且各自的字节数满足 `portBYTE_ALIGNMENT`。改变总量或分割点后，在编译期暴露错误比启动后才遇到线程创建失败更容易定位。链接器的 `._user_heap_stack` 是给 C 堆和主栈预留的另一项；RTOS 任务栈从已经计入两块 RAM 的内核堆中取得，计算静态占用时不要再把任务栈预算加一遍。[CMSIS 内核初始化](../../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c) · [内核配置](../../Core/Inc/FreeRTOSConfig.h)

## 八个创建入口如何被唤醒

`osThreadNew` 传入的 `stack_size` 单位为字节。下表列出各线程的唤醒条件与职责，实际执行节拍与实时性须结合 SystemView 实板观测；注意线程标志可合并，BMI088 数据帧数量以样本队列为准。[线程注册](../../Core/Src/freertos.c) · [八个任务的实现](../../User_File/Task)

| 线程名 | 实际入口 | CMSIS 优先级 | 栈字节 | 触发条件及当前职责 |
| --- | --- | --- | ---: | --- |
| BMI088Task | `BMI088_Task` | `osPriorityHigh2` | 8192 | 无限等待掩码 `0x0003` 的任一线程标志。先处理续传请求，再逐个解算已入队的样本。每批结束时尝试发布健康计数和姿态遥测，两次发布至少间隔 5 ms。 |
| ControlTask | `Control_Task` | `osPriorityHigh1` | 8192 | TIM4 每毫秒置位控制标志。每拍复核健康许可、快照时效和导出状态，关门时丢弃待发运动指令，周期末执行黑匣子采样与计时。控制计算和设备失能动作由应用实现。 |
| CanTxTask | `Can_Tx_Task` | `osPriorityHigh` | 4096 | 处理总线恢复、异步队列和周期槽，随后等待 `BSP_CAN_TX_READY_FLAG`。若一个内核节拍仍未收到事件，就重新检查，覆盖 FIFO 忙等情况。 |
| TransportTask | `Transport_Task` | `osPriorityNormal` | 8192 | 启动 USB，绑定三个欧拉角通道。每轮服务已启用的 CLI，按 `eric.div_ticks` 对循环次数分频发送遥测。每轮结束延时一个内核节拍，实际间隔还包含处理耗时。 |
| TIM_1ms_Task | `TIM1msTask` | `osPriorityLow` | 4096 | 用绝对节拍逐毫秒分发可配置的回调表，包括 W25Q64JV 自动轮询超时检查。板载默认周期为 1、10、50 或 128 毫秒。超期时从当前节拍重排下一次截止点。 |
| StatusTask | `Status_Task` | `osPriorityLow` | 2048 | 每 50 ms 汇总健康，更新主电源检测时间，观察设备和运动许可变化并更新声光反馈。按绝对节拍等待，超期时重排下一次截止点。 |
| InsTask | `Ins_Task` | `osPriorityLow` | 1024 | 无限等待应用标志，保留惯导扩展入口。当前姿态解算由 BMI088Task 承担。 |
| StorageTask | `Storage_Task` | `osPriorityLow` | 4096 | 判断录波启动条件并切换 A/B 区，管理参数、崩溃归档、事件和波形快照。有积压时连续处理，空闲时延时 5 个节拍。U 盘导出期间独占 Flash 读锁，轮询 MSC，每轮延时 1 个节拍。 |

## NVIC 决定谁能打断谁

本工程使用抢占优先级分组，数值越小优先级越高。下表列出应用外设和 HAL 时基中断，名称省略公共后缀 `_IRQn`，子优先级均为 0。TIM4 唤醒控制任务，TIM5 提供微秒时间戳，TIM2 维护 HAL 毫秒时基。内核节拍由 SysTick 提供。[中断配置](../../H7_BSP.ioc) · [外设初始化](../../Core/Src) · [CherryUSB 中断初始化](../../User_File/BSP/USB/bsp_usb_cherry.cpp) · [ST USB 中断初始化](../../USB_DEVICE/Target/usbd_conf.c)

| 抢占优先级 | 中断源 | 在本工程中的位置 |
| ---: | --- | --- |
| 5 | TIM4、TIM5 | TIM4 唤醒控制任务，TIM5 为微秒时间戳计数并在长周期溢出时扩展时间。 |
| 6 | DMA1_Stream0、DMA1_Stream1、EXTI15_10、SPI2 | 接收 BMI088 就绪通知并完成 SPI2 DMA 传输。 |
| 7 | FDCAN1_IT0、FDCAN1_IT1、FDCAN2_IT0、FDCAN2_IT1、FDCAN3_IT0、FDCAN3_IT1 | 三路 CAN 的接收、发送和状态通知共享这一层。 |
| 8 | TIM7、TIM8_UP_TIM13 | 为辅助定时器保留中断层级。 |
| 9 | DMA1_Stream2 至 DMA1_Stream7，DMA2_Stream0 至 DMA2_Stream4，DMA2_Stream6、DMA2_Stream7，UART5、UART7、USART1、USART2、USART3、USART6、USART10 | 这里集中处理串口和其余列出的 DMA 数据流。 |
| 10 | DMA2_Stream5、MDMA、OCTOSPI2 | 这一层覆盖 ADC 的 DMA 数据流和外部存储通道。 |
| 11 | OTG_HS | 服务所选 USB 设备栈。 |
| 15 | TIM2 | [HAL 时基初始化](../../Core/Src/stm32h7xx_hal_timebase_tim.c) 使用 [`TICK_INT_PRIORITY`](../../Core/Inc/stm32h7xx_hal_conf.h)。每毫秒更新一次 HAL 计数。 |

`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 为 5。需要从中断通知任务时，应选择 CMSIS 允许在 ISR 调用的函数，使用允许的优先级和超时参数。优先级数值小于 5 的外设中断不能调用内核服务。这个数值和线程的 `osPriorityHigh` 属于两个独立的调度体系。[FreeRTOS 配置](../../Core/Inc/FreeRTOSConfig.h) · [移植层中断断言](../../User_Config/FreeRTOS_Patch/port_patched.c)

`SYS_Enter_Critical()` 保存 PRIMASK，屏蔽可配置优先级的中断并执行内存屏障。退出时把保存值传回 `SYS_Exit_Critical(primask)`，让嵌套调用回到进入前的屏蔽状态。只在区内处理有界的状态更新，队列通知、阻塞等待和协议处理放到区外。屏蔽太久会推迟这里所有常用外设的响应，单靠提高线程优先级无法补回。移植补丁还在 SysTick 的入口、普通返回和转入调度处插入跟踪钩子，便于用 SystemView 区分中断开销与被唤醒线程的运行时间。[临界区源码](../../User_File/System/Critical/sys_critical.h) · [SysTick 补丁](../../User_Config/FreeRTOS_Patch/port_patched.c)

小型普通数据快照可用 `SYS_Atomic_Copy`，已有目标缓冲区可用 `SYS_Atomic_Copy_Bytes`。读改写与带硬件判定的复合操作仍用显式临界区。[选择接口与边界](../modules/system_and_apps.md#critical-统一复制共享快照)

## 如何解读当前两份链接结果

下表来自默认 CherryUSB 配置的 Release 和 Debug 映射。每个区从起点统计到最高已分配端点，包含段间对齐空间。初始化数据的加载镜像占用 Flash，运行副本占用 RAM；`NOLOAD` 段只计运行空间。调试符号没有被当作 ITCM 内容。链接结果记录当时的构建，源码再次变化后需用对应 preset 重建再更新图表。[机器可读统计](../../Assets/Architecture/architecture_manifest.json)

| 区域 | Release 静态占用 | Debug 静态占用 |
| --- | ---: | ---: |
| FLASH | 168708 B（16.09%） | 195576 B（18.65%） |
| DTCMRAM | 108328 B（82.65%） | 108344 B（82.66%） |
| RAM_DMA | 28352 B（43.26%） | 28352 B（43.26%） |
| RAM_D1 | 183416 B（69.97%） | 183416 B（69.97%） |
| RAM_D2 | 0 B（0.00%） | 0 B（0.00%） |
| RAM_D3 | 4096 B（25.00%） | 4096 B（25.00%） |
| ITCMRAM | 0 B（0.00%） | 0 B（0.00%） |

要判断各任务的运行时栈裕量，须在实板覆盖通信繁忙、错误恢复与正常运行场景，调用 CMSIS 的 `osThreadGetStackSpace`（当前适配层按字节返回历史最小剩余栈量），并配合 SystemView 与调试器观测任务晚点与栈水位。[栈空间换算实现](../../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c) · [调度与工程分层](overview.md)

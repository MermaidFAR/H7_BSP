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

## 两块静态数组如何组成一个 RTOS 堆

`configTOTAL_HEAP_SIZE` 为 65536 字节。CMake 默认把 `H7_FREERTOS_DTCM_HEAP_SIZE` 设为 49152 字节，补丁将余下的 16384 字节放进 `.ram_d1_data.freertos_heap`。两块数组通过 `SYS_FreeRTOS_Heap_Regions` 按地址从低到高交给 `heap_5`，末项用空地址和零长度终止。这样可以让一部分内核对象使用 DTCM，同时为普通数据和主栈留出空间。区域间有地址间隔，单次申请仍须在一块足够大的连续空闲区内完成。[堆区域定义](../../User_Config/FreeRTOS_Patch/heap_regions_patched.c) · [构建参数](../../CMakeLists.txt)

`osKernelInitialize()` 通过 CMSIS 适配层设置这些堆区，之后 CAN 队列和线程才开始分配。补丁中的四条 `_Static_assert` 要求两块内存都非空，并且各自的字节数满足 `portBYTE_ALIGNMENT`。改变总量或分割点后，在编译期暴露错误比启动后才遇到线程创建失败更容易定位。链接器的 `._user_heap_stack` 是给 C 堆和主栈预留的另一项；RTOS 任务栈从已经计入两块 RAM 的内核堆中取得，计算静态占用时不要再把任务栈预算加一遍。[CMSIS 内核初始化](../../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c) · [内核配置](../../Core/Inc/FreeRTOSConfig.h)

## 八个创建入口如何被唤醒

`osThreadNew` 传入的 `stack_size` 单位为字节。下表列出各线程的唤醒条件与职责，实际执行节拍与实时性须结合 SystemView 实板观测；注意线程标志可合并，BMI088 数据帧数量以样本队列为准。[线程注册](../../Core/Src/freertos.c) · [八个任务的实现](../../User_File/Task)

| 线程名 | 实际入口 | CMSIS 优先级 | 栈字节 | 触发条件及当前职责 |
| --- | --- | --- | ---: | --- |
| BMI088Task | `BMI088_Task` | `osPriorityHigh2` | 8192 | 无限等待掩码 `0x0003` 的任一线程标志。收到续传请求后服务 SPI，把陀螺仪队列解算到空，再发布本批健康信息和姿态遥测。任务按事件运行。 |
| ControlTask | `Control_Task` | `osPriorityHigh1` | 8192 | TIM4 每毫秒置位控制标志。任务检查整车健康，关闭运动时丢弃待发周期槽，安全时打开门控。具体控制计算和设备失能动作等待应用实现。 |
| CanTxTask | `Can_Tx_Task` | `osPriorityHigh` | 4096 | 处理总线恢复、异步队列和周期槽，随后等待 `BSP_CAN_TX_READY_FLAG`。若一个内核节拍仍未收到事件，就重新检查，覆盖 FIFO 忙等情况。 |
| TransportTask | `Transport_Task` | `osPriorityNormal` | 8192 | 初始化 USB，处理 CLI 并绑定三个欧拉角通道。每次尝试发送后延时一个内核节拍，传输耗时与 USB 忙状态会影响实际吞吐量。 |
| TIM_1ms_Task | `TIM1msTask` | `osPriorityLow` | 4096 | 用绝对节拍逐毫秒分发可配置的回调表，板载默认周期为 1、10、50 或 128 毫秒。遇到超期时从当前节拍重排下一次截止点，避免突发连发。 |
| StatusTask | `Status_Task` | `osPriorityLow` | 2048 | 按 50 毫秒绝对周期汇总健康、观测事件边沿与电源稳态并更新声光反馈。遇到超期会从当前时间重新安排下一次截止点。 |
| InsTask | `Ins_Task` | `osPriorityLow` | 1024 | 无限等待应用标志，保留惯导扩展入口。当前姿态解算由 BMI088Task 承担。 |
| StorageTask | `Storage_Task` | `osPriorityLow` | 4096 | 管理 FlashDB、崩溃归档、A/B 运行目录、BB02 波形、EV02 事件、故障快照与停机导出。W25Q64JV 的超时检查由毫秒任务维护。 |

## NVIC 决定谁能打断谁

本工程使用抢占优先级分组，数值越小越先获得响应。下面列出应用外设配置的完整阶梯，名称省略公共后缀 `_IRQn`，子优先级均为 0。清单还保留了 CubeMX 的系统异常配置；表中的 TIM4 和 TIM5 与 HAL 的 TIM2 时基承担不同职责。列表以各外设生成的初始化代码、USB 配置和 `.ioc` 对照生成。[中断配置](../../H7_BSP.ioc) · [外设初始化源文件](../../Core/Src) · [USB 中断初始化](../../USB_DEVICE/Target/usbd_conf.c)

| 抢占优先级 | 中断源 | 在本工程中的位置 |
| ---: | --- | --- |
| 5 | TIM4、TIM5 | TIM4 唤醒控制任务，TIM5 为微秒时间戳计数并在长周期溢出时扩展时间。 |
| 6 | DMA1_Stream0、DMA1_Stream1、EXTI15_10、SPI2 | 接收 BMI088 就绪通知并完成 SPI2 DMA 传输。 |
| 7 | FDCAN1_IT0、FDCAN1_IT1、FDCAN2_IT0、FDCAN2_IT1、FDCAN3_IT0、FDCAN3_IT1 | 三路 CAN 的接收、发送和状态通知共享这一层。 |
| 8 | TIM7、TIM8_UP_TIM13 | 为辅助定时器保留中断层级。 |
| 9 | DMA1_Stream2 至 DMA1_Stream7，DMA2_Stream0 至 DMA2_Stream4，DMA2_Stream6、DMA2_Stream7，UART5、UART7、USART1、USART2、USART3、USART6、USART10 | 这里集中处理串口和其余列出的 DMA 数据流。 |
| 10 | DMA2_Stream5、MDMA、OCTOSPI2 | 这一层覆盖 ADC 的 DMA 数据流和外部存储通道。 |
| 11 | OTG_HS | 服务所选 USB 设备栈。 |

`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 为 5。需要从中断通知任务时，应选择 CMSIS 允许在 ISR 调用的函数，使用允许的优先级和超时参数。优先级数值小于 5 的外设中断不能调用内核服务。这个数值和线程的 `osPriorityHigh` 属于两个独立的调度体系。[FreeRTOS 配置](../../Core/Inc/FreeRTOSConfig.h) · [移植层中断断言](../../User_Config/FreeRTOS_Patch/port_patched.c)

`SYS_Enter_Critical()` 保存 PRIMASK，屏蔽可配置优先级的中断并执行内存屏障。退出时把保存值传回 `SYS_Exit_Critical(primask)`，让嵌套调用回到进入前的屏蔽状态。只在区内处理有界的状态更新，队列通知、阻塞等待和协议处理放到区外。屏蔽太久会推迟这里所有常用外设的响应，单靠提高线程优先级无法补回。移植补丁还在 SysTick 的入口、普通返回和转入调度处插入跟踪钩子，便于用 SystemView 区分中断开销与被唤醒线程的运行时间。[临界区源码](../../User_File/System/Critical/sys_critical.h) · [SysTick 补丁](../../User_Config/FreeRTOS_Patch/port_patched.c)

## 如何解读当前两份链接结果

下表来自默认 CherryUSB 配置的 Release 和 Debug 映射。每个区从起点统计到最高已分配端点，包含段间对齐空间。初始化数据的加载镜像占用 Flash，运行副本占用 RAM；`NOLOAD` 段只计运行空间。调试符号没有被当作 ITCM 内容。链接结果记录当时的构建，源码再次变化后需用对应 preset 重建再更新图表。[机器可读统计](../../Assets/Architecture/architecture_manifest.json)

| 区域 | Release 静态占用 | Debug 静态占用 |
| --- | ---: | ---: |
| FLASH | 167760 B（16.00%） | 194524 B（18.55%） |
| DTCMRAM | 108328 B（82.65%） | 108344 B（82.66%） |
| RAM_DMA | 28352 B（43.26%） | 28352 B（43.26%） |
| RAM_D1 | 186968 B（71.32%） | 186968 B（71.32%） |
| RAM_D2 | 0 B（0.00%） | 0 B（0.00%） |
| RAM_D3 | 4096 B（25.00%） | 4096 B（25.00%） |
| ITCMRAM | 0 B（0.00%） | 0 B（0.00%） |

要判断各任务的运行时栈裕量，须在实板覆盖通信繁忙、错误恢复与正常运行场景，调用 CMSIS 的 `osThreadGetStackSpace`（当前适配层按字节返回历史最小剩余栈量），并配合 SystemView 与调试器观测任务晚点与栈水位。[栈空间换算实现](../../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c) · [调度与工程分层](overview.md)

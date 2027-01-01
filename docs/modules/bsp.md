# 板级总线接口

这六个模块负责接管外设，设备层负责解释协议。下文引用的声明来自当前头文件。历史实测注明其覆盖条件。各总线的任务和中断优先级可查[内存与实时调度](../architecture/memory_dma_rtos.md)。

## CAN · FDCAN 将一次性指令与周期目标分开排队

**源码位置**　[User_File/BSP/CAN/bsp_can.h](../../User_File/BSP/CAN/bsp_can.h) · [User_File/BSP/CAN/bsp_can.c](../../User_File/BSP/CAN/bsp_can.c)

**管理对象与接口**　入口由 `BSP_CAN_ConfigInit` 在内核对象可创建时配置。内部 `CAN_Bus_t` 分别保存三条总线的队列和待重试帧，`Struct_CAN_Tx_Msg` 描述一条帧。`CAN_Tx_Submit` 适用于普通一次性指令。允许驱动运动的一次性指令使用 `CAN_Tx_SubmitMotion`。连续目标用 `CAN_Tx_Perform` 更新同一总线和标准 ID 的最新值。上述接口返回软件队列/槽位接收状态，硬件发送与对端执行以总线反馈为准。

```cpp
void BSP_CAN_ConfigInit(void);
bool CAN_Tx_Submit(const Struct_CAN_Tx_Msg *tx_msg);
bool CAN_Tx_SubmitMotion(const Struct_CAN_Tx_Msg *tx_msg);
bool CAN_Tx_Perform(const Struct_CAN_Tx_Msg *tx_msg);
void BSP_CAN_SetMotionAllowed(bool allowed);
```

**缓冲区与中断**　驱动用外设专用 Message RAM 和硬件 FIFO。提交时复制有效载荷，数据长度限于 1 至 8 字节。回调中拿到的接收数据只在本次分发期间有效。每条总线有深度为 16 的命令队列，周期槽共 32 个，同一键的新版目标替换旧版。

**回调与恢复**　`BSP_CAN_RegisterCallback` 按总线和接收 ID 注册函数与上下文，匹配的一条帧可分发给多个不同实例。应让实例长期存活，收到数据时核对真实长度。发送任务等待线程标志并以一个节拍超时重试。当出现 Bus-Off 时，恢复流程先取消硬件待发请求，再清旧槽、更新总线代次。任务不会因一条总线忙而阻塞另一条。

**验证范围**　已完成 CAN1 与 CAN2 双节点周期帧收发验证（2026-09-27）；CAN3 对端联调与异常发帧归因待实机补测。

## UART · UART 在另一块缓冲区继续接收

**源码位置**　[User_File/BSP/UART/bsp_uart.h](../../User_File/BSP/UART/bsp_uart.h) · [User_File/BSP/UART/bsp_uart.cpp](../../User_File/BSP/UART/bsp_uart.cpp)

**管理对象与接口**　`Struct_UART_Manage_Object` 逐口保存句柄、一个接收回调、两块接收缓冲和一块发送缓冲。`UART_Get_Manage_Object` 识别七个实例，启动代码传入空回调。接串口协议时，由应用在所用接口安装一个足够短的接收函数。

```cpp
Struct_UART_Manage_Object *UART_Get_Manage_Object(const UART_HandleTypeDef *huart);
void UART_Init(UART_HandleTypeDef *huart, UART_Callback Callback_Function);
uint8_t UART_Transmit_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length);
void UART_TIM_1ms_Recover_PeriodElapsedCallback(void);
```

**缓冲区与中断**　管理对象位于 32 字节对齐的 `.dma_buffer`。有 RX DMA 时在短临界区内启用接收到空闲并关闭半传输中断（防止启动窗口被错误中断打断引发 IDLE 重入），切换好下一块缓冲后再交给回调。每块缓冲为 512 字节，异步消费应在返回前复制实际的 `Length` 个字节。有 TX DMA 时提交前复制到专用缓冲，忙时返回 `HAL_BUSY`。无 TX DMA 时走有超时的阻塞发送。

**回调与恢复**　错误中断仅记录错误并置 `Rx_Restart_Pending`。周期服务每毫秒被调用，每十次尝试清理错误并重启待恢复的接收。当前 `usart.c` 给 UART8 和 UART9 也分配了 DMA，但两个口不在这份 BSP 管理表中。USART1 和 USART6 出现在管理表内，却未绑定接收 DMA。扩展串口时要同时核对这两处。

**验证范围**　已完成固件构建与发送缓冲寿命的主机回归；七路串口逐路双向压力测试待上板实测。

## SPI · SPI 事务独占片选和收发缓冲

**源码位置**　[User_File/BSP/SPI/bsp_spi.h](../../User_File/BSP/SPI/bsp_spi.h) · [User_File/BSP/SPI/bsp_spi.cpp](../../User_File/BSP/SPI/bsp_spi.cpp)

**管理对象与接口**　每个 `Struct_SPI_Manage_Object` 持有一套片选、一个回调和事务状态。启动代码为 SPI2 绑定 BMI088 回调，为 SPI6 绑定空回调。应用通过下列入口发起事务，并检查返回的 HAL 状态。

```cpp
void SPI_Init(SPI_HandleTypeDef *hspi, SPI_Callback Callback_Function);
uint8_t SPI_Transmit_Receive_Data(SPI_HandleTypeDef *hspi, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState Activate_Level, const uint8_t *Tx_Data, uint16_t Tx_Length, uint16_t Rx_Length, bool Blocking = false);
bool SPI_Recover(SPI_HandleTypeDef *hspi);
```

**缓冲区与中断**　两个缓冲都由驱动持有，管理对象位于 32 字节对齐的 `.dma_buffer`。全双工操作按发送与接收长度之和检查 512 字节容量。SPI2 可异步通过 DMA 传输。主动选择阻塞或使用 SPI6 时在调用处完成。片选有效期间再从其他路径修改 GPIO 会破坏同一帧。

**回调与恢复**　异步全双工完成后，BSP 释放片选、记录接收时间、调用设备回调并归还事务。回调应处理或复制当前帧，避免在回调内抢占尚未归还的管理对象。`SPI_Recover` 中止 SPI 并核对 DMA 通道是否真正停止。失败时保留待恢复状态。异常回调查 `Callback_Anomaly_Count`，SPI2 超时还可查看 `SPI2_Timeout_Snapshot`。

**验证范围**　当前源码已将 SPI2 接到 BMI088、SPI6 接到灯珠。9 月的 FIFO 和 WS2812 回归属于主机测试，当前 BMI088 配置与异常恢复时序仍须在目标板上核实。

## USB · 双 CDC、WinUSB 与只读导出

**源码位置**　[User_File/BSP/USB/bsp_usb.h](../../User_File/BSP/USB/bsp_usb.h) · [bsp_usb_cherry.cpp](../../User_File/BSP/USB/bsp_usb_cherry.cpp) · [bsp_usb.cpp](../../User_File/BSP/USB/bsp_usb.cpp) · [sys_virtual_fat.cpp](../../User_File/System/Storage/sys_virtual_fat.cpp)

**管理对象与接口**　`Transport_Task` 调用 `USB_Device_Start()` 启动所选协议栈。默认 `H7_USB_USE_CHERRYUSB=ON`，OTG_HS 使用 PA11/PA12 内置 FS PHY（12 Mbit/s，Bulk 包长上限 64 字节，开发 VID/PID 为 `CAFE:4723`，量产请更换为授权标识）。构建时传入 `-DH7_USB_USE_CHERRYUSB=OFF` 可切回原 ST 单 CDC，此时复合接口停用、CLI 仍经 RTT 工作。

| 接口 | 端点 | 用途 |
| --- | --- | --- |
| 0/1 | EP1 双向，EP2 中断 IN | CDC0 默认承载 EricTool。用 `USB_Init(callback)` 替换接收处理，`USB_Transmit_Data` 发送原始字节。 |
| 2/3 | EP3 双向，EP4 中断 IN | CDC1 通过 `USB_CLI_Set_Rx_Callback` 接收以 CR 或 LF 结束的 [CLI 命令](system_and_apps.md)，输入 `help` 查看命令列表。 |
| 4 | EP5 双向 | WinUSB（MS OS 2.0 GUID `{FFAA4316-57DD-416F-8E32-B7783410F455}`），每帧含 2 字节小端长度头及 1 至 512 字节载荷；接收回调直接获得去头载荷。 |
| 5 | EP6 双向 | 只读 MSC，默认报告无介质，写命令返回 `DATA PROTECT`。 |

**缓冲区与中断**　发送接口内部复制载荷，忙时返回 `USBD_BUSY`，三个通道各自管理在途帧。接收回调在 USB 中断上下文运行，缓冲区仅在回调返回前有效，耗时解析交由任务执行。

**停机导出与卷内容**　确认机器人停机后，按住板载 Key 上电，或在运动许可关闭时发送 `msc on`（任务亦可调用 `USB_MSC_Set_Export_Mode(true)`）。导出期间控制任务关闭 CAN 运动许可并暂停采样，StorageTask 独占外部 Flash 读锁；主机弹出卷后执行 `msc off` 释放读锁并恢复正常联锁（仅拔线不会自动退出导出态）。虚拟 FAT16 卷固定生成 `HEALTH.TXT`、`PARAMS.TXT`、`CRASH.TXT` 与 `LOG_RAW.BIN`（共 4,120 个 4 KiB 簇，实际日志分区 7,936 KiB，未用区按需补零）。复制 `LOG_RAW.BIN` 后运行 `python3 tools/parse_blackbox.py LOG_RAW.BIN -o flight.csv`：BB01 帧格式不含逐帧 CRC，解析器按帧头与序号从原始分区字节恢复跨扇区记录，时间戳为每次开机的微秒数。

**验证范围**　[VirtualFAT 主机回归](../../Tests/VirtualFAT) 覆盖模拟 USB 控制器、真实 CherryUSB 类驱动与 FlashDB 读写；Windows 驱动绑定、热插拔与 OSPI 实板时序按目标板复核。

## OSPI · OSPI 将命令阶段和数据阶段交给不同的完成路径

**源码位置**　[User_File/BSP/OSPI/bsp_ospi.h](../../User_File/BSP/OSPI/bsp_ospi.h) · [User_File/BSP/OSPI/bsp_ospi.cpp](../../User_File/BSP/OSPI/bsp_ospi.cpp)

**管理对象与接口**　`Struct_OSPI_Manage_Object` 管理每个实例的发送、接收与状态匹配回调。启动代码为 `hospi2` 绑定 W25Q64JV 的三条路由。纯命令由 `OSPI_Command` 同步提交。需要数据的事务先发命令再启动硬件搬运。

```cpp
HAL_StatusTypeDef OSPI_Command(OSPI_HandleTypeDef *hospi, OSPI_RegularCmdTypeDef *Command);
HAL_StatusTypeDef OSPI_Command_Transmit_Data(OSPI_HandleTypeDef *hospi, OSPI_RegularCmdTypeDef *Command);
HAL_StatusTypeDef OSPI_Command_Receive_Data(OSPI_HandleTypeDef *hospi, OSPI_RegularCmdTypeDef *Command);
HAL_StatusTypeDef OSPI_Auto_Polling(OSPI_HandleTypeDef *hospi, OSPI_AutoPollingTypeDef *Config);
bool OSPI2_Recover(OSPI_HandleTypeDef *hospi);
```

**缓冲区与中断**　`OSPI1_Manage_Object` 和 `OSPI2_Manage_Object` 位于 32 字节对齐的 `.dma_buffer`，各有 512 字节发送和接收缓冲。配置中的 OCTOSPI2 绑定 MDMA。模块验证 `DataMode` 和 `NbData` 后才发起数据传输。

**回调与恢复**　分段读写、扇区擦除和 Quad 设置由发起任务独占。间接模式下，1 ms 服务在出错或超时后保留缓冲区并尝试中止。HAL 进入 ERROR 且硬件空闲时，或 BUSY 持续、中止中断丢失达 5 s 时，服务调用 `OSPI2_Recover` 重建 OCTOSPI2 和所属 MDMA 通道，保留回调。MDMA 请求仍在途或重建失败时，Flash 保持不可用。写擦恢复还须确认 WIP 清零。

**验证范围**　[OSPI/Flash 状态机主机回归](../../Tests/Boundary_Regression/storage/storage_test.cpp) 使用 HAL 和寄存器替身；擦写读回、复位后引脚时钟、共享 MDMA 中断及恢复耗时在目标板上复核。

## ADC · ADC 完成标志和时间戳决定读数是否可用

**源码位置**　[User_File/BSP/ADC/bsp_adc.h](../../User_File/BSP/ADC/bsp_adc.h) · [User_File/BSP/ADC/bsp_adc.cpp](../../User_File/BSP/ADC/bsp_adc.cpp)

**管理对象与接口**　`Struct_ADC_Manage_Object` 持有外设句柄、定长 `ADC_Data`、采样时间以及有效标志。驱动能识别 ADC1 至 ADC3。当前启动路径只用 `ADC_Init(&hadc1, 1)` 为板载电源建立一个采样项。

```cpp
bool ADC_Init(ADC_HandleTypeDef *hadc, uint16_t Sample_Number);
void ADC_TIM_10ms_PeriodElapsedCallback(void);
```

**缓冲区与中断**　三份管理对象都进入 32 字节对齐的 `.dma_buffer`。一次采样项数必须在 1 至 `ADC_BUFFER_SIZE` 之间，当前容量为 128 个 16 位值。初始化先做单端校准，再把管理对象内的数组交给 DMA。

**回调与恢复**　BSP 拥有 HAL 完成和错误回调。完成时登记采样时间并核对错误和溢出位，出错时撤销 `Sample_Valid`。10 ms 后台服务专门维护 ADC1。发现 DMA 停转或 ADC 出错时先停 DMA，清除残留状态，再重新挂一项采样。使用者应通过设备层同时检查有效性和样本年龄。

**验证范围**　9 月记录了采样初始化和错误处理的主机回归。电压分压比、参考电压及目标板在负载变化时的实际误差仍需在对应硬件上测量。

验证记录见[项目说明](../../README.md)和[更新日志](../../CHANGELOG.md)。驱动上方的器件协议、健康上报与任务接入分别见[设备参考](devices.md)和[系统与应用](system_and_apps.md)。

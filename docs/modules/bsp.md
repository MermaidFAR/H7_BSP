# 板级总线接口

这六个模块负责接管外设，设备层负责解释协议。下文引用的声明来自当前头文件。历史实测注明其覆盖条件。各总线的任务和中断优先级可查[内存与实时调度](../architecture/memory_dma_rtos.md)。

## CAN · FDCAN 将一次性指令与周期目标分开排队

**源码位置**　[User_File/BSP/CAN/bsp_can.h](../../User_File/BSP/CAN/bsp_can.h) · [User_File/BSP/CAN/bsp_can.c](../../User_File/BSP/CAN/bsp_can.c)

**管理对象与接口**　入口由 `BSP_CAN_ConfigInit` 在内核对象可创建时配置。内部 `CAN_Bus_t` 分别保存三条总线的队列和待重试帧，`Struct_CAN_Tx_Msg` 描述一条帧。`CAN_Tx_Submit` 适用于普通一次性指令。允许驱动运动的一次性指令使用 `CAN_Tx_SubmitMotion`。连续目标用 `CAN_Tx_Perform` 更新同一总线和标准 ID 的最新值。返回成功只表示软件接纳了消息。

```cpp
void BSP_CAN_ConfigInit(void);
bool CAN_Tx_Submit(const Struct_CAN_Tx_Msg *tx_msg);
bool CAN_Tx_SubmitMotion(const Struct_CAN_Tx_Msg *tx_msg);
bool CAN_Tx_Perform(const Struct_CAN_Tx_Msg *tx_msg);
void BSP_CAN_SetMotionAllowed(bool allowed);
```

**缓冲区与中断**　驱动用外设专用 Message RAM 和硬件 FIFO。提交时复制有效载荷，数据长度限于 1 至 8 字节。回调中拿到的接收数据只在本次分发期间有效。每条总线有深度为 16 的命令队列，周期槽共 32 个，同一键的新版目标替换旧版。

**回调与恢复**　`BSP_CAN_RegisterCallback` 按总线和接收 ID 注册函数与上下文，匹配的一条帧可分发给多个不同实例。应让实例长期存活，收到数据时核对真实长度。发送任务等待线程标志并以一个节拍超时重试。当出现 Bus-Off 时，恢复流程先取消硬件待发请求，再清旧槽、更新总线代次。任务不会因一条总线忙而阻塞另一条。

**验证范围**　2026-09-27 的记录覆盖 CAN1 与 CAN2 双节点的周期帧接收现象。CAN3 对端及异常发帧的实机归因仍待确认。该观察只适用于记录中的节点和条件。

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

**验证范围**　仓库记录了构建和发送缓冲寿命的主机回归。README 没有给出当前七个端口逐路、双向压力测试的实板结果。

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

## USB · USB CDC 为在途帧保留独立缓冲

**源码位置**　[User_File/BSP/USB/bsp_usb.h](../../User_File/BSP/USB/bsp_usb.h) · [User_File/BSP/USB/bsp_usb.cpp](../../User_File/BSP/USB/bsp_usb.cpp)

**管理对象与接口**　`USB0_Manage_Object` 持有 `Struct_USB_Manage_Object` 的接收回调和双缓冲。`System_Init` 先调用 `USB_Init(nullptr)` 完成管理对象清零与指针初始化，随后 `Transport_Task` 调用 `MX_USB_DEVICE_Init` 启动 USB Device；若应用需要处理主机下行，再通过 `USB_Init(callback)` 绑定回调即可。

```cpp
void USB_Init(USB_Callback Callback_Function);
uint8_t USB_Transmit_Data(uint8_t *Data, uint16_t Length);
void USB_ReceiveCallback(uint8_t *Buffer, uint16_t Size);
```

**缓冲区与中断**　管理对象放在 32 字节对齐的 `.dma_buffer`。发送前检查枚举状态、提交标志与 CDC 的 `TxState`，最多复制 512 字节到专用缓冲。调用方可在函数返回后复用自己的数据。USB 返回 `USBD_BUSY` 时在途帧仍占用端点。

**回调与恢复**　CDC 接收中断传入实际缓冲地址。重新枚举可能让底层改回 `UserRxBufferHS`。驱动根据本次地址选择另一块接收缓冲，重新挂好端点才分发上层回调。未完成初始化时只恢复接收，业务不要持有交回的缓冲指针。

**验证范围**　重枚举与在途缓冲问题有主机回归记录。默认任务接入了 USB 遥测，当前 README 没有给出新固件在不同主机上的长时间重连测试结论。

## OSPI · OSPI 将命令阶段和数据阶段交给不同的完成路径

**源码位置**　[User_File/BSP/OSPI/bsp_ospi.h](../../User_File/BSP/OSPI/bsp_ospi.h) · [User_File/BSP/OSPI/bsp_ospi.cpp](../../User_File/BSP/OSPI/bsp_ospi.cpp)

**管理对象与接口**　`Struct_OSPI_Manage_Object` 管理每个实例的发送、接收与状态匹配回调。启动代码为 `hospi2` 绑定 W25Q64JV 的三条路由。纯命令由 `OSPI_Command` 同步提交。需要数据的事务先发命令再启动硬件搬运。

```cpp
HAL_StatusTypeDef OSPI_Command(OSPI_HandleTypeDef *hospi, OSPI_RegularCmdTypeDef *Command);
HAL_StatusTypeDef OSPI_Command_Transmit_Data(OSPI_HandleTypeDef *hospi, OSPI_RegularCmdTypeDef *Command);
HAL_StatusTypeDef OSPI_Command_Receive_Data(OSPI_HandleTypeDef *hospi, OSPI_RegularCmdTypeDef *Command);
HAL_StatusTypeDef OSPI_Auto_Polling(OSPI_HandleTypeDef *hospi, OSPI_AutoPollingTypeDef *Config);
```

**缓冲区与中断**　`OSPI1_Manage_Object` 和 `OSPI2_Manage_Object` 位于 32 字节对齐的 `.dma_buffer`，各有 512 字节发送和接收缓冲。配置中的 OCTOSPI2 绑定 MDMA。模块验证 `DataMode` 和 `NbData` 后才发起数据传输。

**回调与恢复**　一个实例的一套缓冲归事务所有。Flash 的分段读写和 Quad 模式设置由发起任务独占，其他调用者须等待事务释放。命令失败直接返回其 HAL 状态，不能再启动数据阶段。发生错误或超时时，1 ms 服务先恢复总线，再确认写擦已结束，随后释放忙状态。DMA 发送结束本身不足以认定页编程完成。

**验证范围**　2026-09-25 的 Communication、Initialization、Boundary 回归使用主机替身。记录未覆盖真实 Flash 擦写时序和目标板上的 MDMA 争用。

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

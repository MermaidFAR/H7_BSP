# 板载器件与外接设备

板载器件由 `System_Init` 配置，设备是否工作还取决于中断路由和周期任务。外接电机的实例由应用创建，反馈回调和健康探针都需要在实例有效期间运行。下文描述当前固件的接入状态，历史实测范围可查[项目说明](../../README.md)和[更新日志](../../CHANGELOG.md)。

## BMI088 · 从采样到姿态发布

`Class_BMI088` 同时持有 `Class_BMI088_Accel` 和 `Class_BMI088_Gyro`。前者识别加速度计、读取加速度与温度，并控制加热 PWM。后者从陀螺仪 FIFO 读出带时间戳的样本，交给软件队列。两个芯片使用不同片选，但共享 SPI2。初始化先完成两个子设备的配置与 VQF 建立，成功后系统才调用 `Start_FIFO_Acquisition` 开始采集。若初始化失败，系统记录 `SYSTEM_INIT_ERROR_BMI088`。[主类声明](../../User_File/Device/Onboard/BMI088/bsp_bmi088.h) · [主类实现](../../User_File/Device/Onboard/BMI088/bsp_bmi088.cpp) · [加速度计](../../User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel.h) · [陀螺仪](../../User_File/Device/Onboard/BMI088/Gyro/bsp_bmi088_gyro.h)

### 在初始化前区分标定、安装方向与滤波参数

| 头文件接口 | 配置内容与生效条件 |
| --- | --- |
| `void Set_VQF_Config(const Struct_BMI088_VQF_Config &config);` | `Struct_BMI088_VQF_Config` 指定陀螺和加速度的更新周期及滤波参数。初始化后调用会直接返回。 |
| `bool Set_Calibration(const Struct_BMI088_Calibration &calibration);` | `Accel_Affine` 是加速度计的仿射线性部分，`Accel_Bias_G` 是以 g 表示的加法偏置，`Gyro_Zero_Offset` 是叠加到有效陀螺读数的固定偏置。输入必须有限，加速度变换的行列式须大于 `1.0e-6f`。 |
| `bool Set_Mount_Rotation(const Class_Matrix_f32<3, 3> &rotation_matrix);` | 输入把传感器坐标变换到机体坐标。应满足 RᵀR = I 且 det(R) = +1。驱动对行列式和各正交项使用 `1.0e-3f` 容差。镜像、非正交矩阵及初始化后的改动都会返回失败。 |

先以传感器自己的坐标系完成标定，再单独传入安装方向。驱动缓存两者的乘积，并将加速度偏置也旋转到机体系。有效陀螺样本先加固定偏置，再按同一安装矩阵旋转。把安装角写入仅作用于加速度计的标定矩阵会让两种传感器的轴对不上。两项布尔接口返回成功后再启动器件，缺省值采用单位阵和零偏置。

当前 `System_IMU_Configure` 调用 `Set_VQF_Config`，设置 `Gyro_D_T = 0.0005f` 和 `Accel_D_T = 0.004f`。BMI088 直接使用 `Get_Quaternion_6D()` 返回的六轴 VQF 四元数发布姿态。该启动函数使用默认标定和单位安装矩阵。[当前整机参数](../../User_File/System/IMU/sys_imu.cpp)

### SPI2 如何同时服务三个请求

数据就绪中断登记对应时间，`BMI088_Service_Transfer` 以轮转方式服务加速度、陀螺仪和温度请求。一次只允许一个事务拥有片选。`Enum_BMI088_SPI_State` 位于主类内部，分出以下六种阶段。

| 状态 | 为什么需要这个阶段 |
| --- | --- |
| `BMI088_SPI_STATE_IDLE` | 总线可接纳下一条已就绪请求。 |
| `BMI088_SPI_STATE_STARTING` | 软件已经登记所有者，HAL 启动操作仍可能被完成中断抢先。 |
| `BMI088_SPI_STATE_COMPLETED_DURING_START` | 完成回调已在启动函数返回前到达，启动方据此归还总线，避免误判为还在传输。 |
| `BMI088_SPI_STATE_IN_FLIGHT` | DMA 已启动但未完成，保留事务开始时间用于检测超时。 |
| `BMI088_SPI_STATE_RECOVERING` | 恢复方独占 SPI 与 DMA，避免其他调用者同时重启。 |
| `BMI088_SPI_STATE_RECOVERY_PENDING` | 上次恢复未成功，等待重试间隔，避免无限紧循环。 |

公开入口为 `void BMI088_Service_Transfer(bool allow_recovery = false);`。中断路径使用缺省参数，任务路径才允许执行恢复。超过 `TRANSFERING_TIMEOUT`（1000 µs）的在途请求会记录 SPI2 快照。恢复失败后至少等待 `RECOVERY_RETRY_INTERVAL_US`（10000 µs）。`Enum_BMI088_SPI_Recovery_Reason` 分别标记三类请求的超时或启动失败，也能记录 HAL 错误。调查持续丢帧时，应区分传输没有完成、启动没有成功，以及 FIFO 或软件队列确实溢出这几种原因。[SPI 事务实现](../../User_File/BSP/SPI/bsp_spi.cpp)

### VQF 在任务中消化样本

完成回调向 `BMI088Task` 发送续传或数据就绪标志。任务逐个取出陀螺样本，按设定周期积分，等陀螺样本时间追上待融合的加速度样本再修正重力方向。乱序时间戳会被计数并跳过。长间隙触发 VQF 复位。后台每 128 ms 请求温度并运行加热控制，温度失效或供电条件异常时，加热器可以将 PWM 置零。[解算任务](../../User_File/Task/BMI088_Task.cpp) · [温控实现](../../User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel.cpp)

`bool Get_Health_Snapshot(Struct_BMI088_Health_Snapshot &snapshot, uint64_t &sample_us) const;` 在短临界区内复制诊断及最近样本时间。有有效发布且样本时间非零才返回成功。`Published_At_Us` 记录诊断发布时间（最短间隔 5 ms），`sample_us` 记录陀螺仪实际样本时间，按需分别读取。诊断中包括 `SPI_Transfer_Timeout_Counter`、`Gyro_Queue_Drop_Count`、`Timestamp_Anomaly_Counter` 与 `VQF_Reset_Counter`。仓库中的主机回归已覆盖 FIFO 与标定逻辑，实际标定效果、姿态方向与采样时序待上板复核。[快照字段与接口](../../User_File/Device/Onboard/BMI088/bsp_bmi088.h)

## W25Q64JV · 在任务中等待 Flash 完成

`Class_W25Q64JV` 绑定 OSPI2。`Enum_W25Q64JV_Command` 将读、写、擦除及状态寄存器访问的操作码集中定义。默认初始化为 `W25Q64JV_Mode_Normal`，以阻塞方式最多五次确认三字节 JEDEC ID，再允许读写。源码还提供内存映射模式，当前启动采用普通模式。[器件声明](../../User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv.h) · [初始化](../../User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv.cpp) · [寄存器命令](../../User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv_register.h)

`inline bool Read_Data(void *Dest, uint32_t Address, uint32_t Length);` 按 OSPI 缓冲容量分段读取。`inline bool Write_Data(const void *Src, uint32_t Address, uint32_t Length);` 按 256 字节页边界拆分并逐页写使能。应用负责事先安排扇区擦除。只能在允许阻塞的任务里调用。写到中途返回失败时，先前的页可能已落盘。1 ms 后台服务负责自动轮询超时。整机存储业务由 `Storage_Task` 统一承载，负责挂载 FlashDB、管理参数表、归档崩溃记录、刷写 500 Hz 黑匣子以及响应停机 MSC 导出。[周期回调表](../../User_File/Task/TIM_1ms_Task.cpp) · [存储任务](../../User_File/Task/Storage_Task.cpp) · [存储与导出说明](system_and_apps.md)

`bool Erase_Sector(uint32_t Address);` 在普通模式下阻塞擦除一个 4 KiB 扇区。地址须小于 `W25Q64JV_FLASH_SIZE` 且按 4096 字节对齐。任务独占写使能（最多等待 500 ms）和擦除（最多等待 800 ms）两个阶段。返回 `false` 时擦除可能仍在进行，后台恢复完成前设备保持忙。重建失败后 `Is_Initialized()` 和 `Is_Ready()` 均返回 `false`。

`Set_Write_Enable()` 成功仅表示已提交命令及轮询。SR1 满足 WEL=1、WIP=0 后，只有提交任务可使用这次写授权。编程或擦除后等待 WIP=0。分步接口需调用方自行串行化，多任务优先使用 `Write_Data` 和 `Erase_Sector`。

## Power · 先检查采样有效性，再判断欠压

`Class_Power` 管理两路 24 V 和一路 5 V 的 GPIO 输出。当前启动显式将三路置为启用。`bool Get_Power_Voltage(float *voltage, uint64_t *sample_timestamp_us = nullptr) const;` 从 ADC1 采样值换算母线电压，并给出样本时间。换算采用 16 位满量程、3.3 V 参考和 11∶1 分压。样本过期（超过 100000 µs）、ADC 溢出或采集失效时返回 `false`，调用方须先检查返回值再消费电压。[驱动声明](../../User_File/Device/Onboard/Power/bsp_power.h) · [电压换算](../../User_File/Device/Onboard/Power/bsp_power.cpp)

健康服务将有效电压与 `SYS_HEALTH_MIN_POWER_V`（默认 `18.0f`）比较，低于门限记为 `HEALTH_REASON_UNDERVOLTAGE`。采样失效走 `HEALTH_REASON_ADC` 的判定路径。电源健康异常会撤销运动许可；`Set_DC24_0`、`Set_DC24_1` 与 `Set_DC5` 由应用按需独立控制，欠压告警时硬件电源输出保持原态，如需切断外设供电由业务主动调用对应接口。[健康判定](../../User_File/System/Health/sys_health.cpp)

## WS2812 · 状态任务定颜色，后台任务发送

`inline void Set_Color(const Struct_WS2812_Color &color, float brightness = 1.0f);` 保存颜色。10 ms 后台回调按绿、红、蓝的顺序编码，交给 SPI6。已成功写过且颜色相同时跳过发送。发送失败时保留再次写入的机会。状态任务定期设置健康指示色，其他任务若争用同一灯珠，其效果会被下次状态更新覆盖。[接口](../../User_File/Device/Onboard/WS2812/bsp_ws2812.h) · [编码与重试](../../User_File/Device/Onboard/WS2812/bsp_ws2812.cpp)

## Buzzer · 告警响度与健康许可分别控制

`void Set_Sound(float frequency, float loudness);` 通过 TIM12 的 `TIM_CHANNEL_2` 更新 PWM。驱动检查输入并把响度限制在 0 至 1。状态任务进入离线状态时发短音，故障状态则周期提醒。调试时使用 `Sys_Health_Set_Buzzer_Mute` 静音，灯效与健康判定仍照常运行。[蜂鸣器接口](../../User_File/Device/Onboard/Buzzer/bsp_buzzer.h) · [PWM 实现](../../User_File/Device/Onboard/Buzzer/bsp_buzzer.cpp) · [健康提示](../../User_File/System/Health/sys_status.cpp)

## Key · 将电平采样与按键边沿分开

`Class_Key` 的 `void TIM_50ms_Read_PeriodElapsedCallback();` 读取 GPIO，`void TIM_1ms_Process_PeriodElapsedCallback();` 比较先前与当前采样，生成空闲、按下、按下边沿或松开边沿。空闲电平为 `GPIO_PIN_SET`。边沿状态只保留到下一次处理，低频业务若需保留每次事件，应在自己的消费路径中锁存边沿。加快读取状态函数本身不会提高 GPIO 的采样率。[接口](../../User_File/Device/Onboard/Key/bsp_key.h) · [按键处理](../../User_File/Device/Onboard/Key/bsp_key.cpp)

## QDrive · 为 QD4310 实例同时建立反馈和健康探针

1. 应用创建生命周期覆盖运行期的 `QD4310_t`，调用 `bool QD4310_Init(QD4310_t *motor, uint8_t id, FDCAN_HandleTypeDef *hfdcan);`。实例 ID 范围为 0 至 7。驱动为它注册健康探针和对应总线上的反馈回调。CAN 注册失败时撤回已登记的探针。应用必须检查初始化结果。
2. 成功注册后，驱动按 `0x500 + motor->id` 接收八字节反馈，更新 `enabled`、以 rpm 表示的 `speed`、以 rad 表示的 `angle` 和以 A 表示的 `current`。健康服务从最后反馈时间判断新鲜度，默认 `QD4310_FEEDBACK_TIMEOUT_MS` 为 100。当前探针暂未接入驱动器内部故障码，`Drive_Fault` 固定置 `false`。
3. 命令从 `0x400 + motor->id` 发出。`QD4310_SetCurrent`、`QD4310_SetSpeed`、`QD4310_SetLowSpeed`、`QD4310_SetAngle` 更新周期槽。`QD4310_Enable` 与 `QD4310_SetStepAngle` 使用运动命令队列。`QD4310_Disable` 可提交失能。布尔返回值反映提交状态，设备实际执行以反馈帧为准。

本工程提供了协议和注册实现，默认业务任务尚未创建该型号的整车闭环。[补充命令与反馈字段](../../User_File/Device/Peripheral/Motor/QDrive/qd4310.h) · [发送和反馈实现](../../User_File/Device/Peripheral/Motor/QDrive/qd4310.c)

## EricTool · 先绑定通道，再选择上行和下行协议

`Class_EricTool_USB` 与 `Class_EricTool_UART` 的 `void Set_Data(const volatile float *const *Channels, uint8_t Count);` 复制通道指针，最多 24 个。通道指向的 float 需在每次发送时仍然有效。JustFloat 上行按通道顺序打包，默认四字节尾标为 `0x7f800000`。当前 `Transport_Task` 在 USB 上绑定 yaw、pitch、roll 三个弧度值，每个 RTOS 节拍尝试发送，样本内容跟随 BMI088 的发布节拍。[EricTool 接口](../../User_File/Device/Peripheral/EricTool/erictool.h) · [遥测配置](../../User_File/System/Transport/sys_transport.cpp)

下行解析器接受 `variable:value#`，解析后读取 `Get_Variable_Index` 和 `Get_Variable_Value`。变量名未匹配或格式错误时索引为 -1。CherryUSB 的 CDC0 已绑定分帧回调，应用通过 `EricTool_USB.Init` 提供长期有效的名字典。调用 `EricTool_USB.Set_Transport(ERICTOOL_USB_TRANSPORT_WINUSB)` 可将上行切至 [WinUSB](bsp.md)，下行字典仍走 CDC0。ST 和 UART 后端由应用转交 `USB_RxCallback` 或 `UART_RxCpltCallback`。默认启动使用空字典，传输任务仅绑定上行通道。实现没有把收到的数字自动写进控制参数。[打包和下行解析](../../User_File/Device/Peripheral/EricTool/erictool.cpp)

## DJImotor · 按物理控制帧划分发送所有者

`Class_DJIMotor` 接入 M2006、M3508 与 GM6020，配置对象确定 FDCAN、反馈来源、控制回路和限幅。实例成功初始化时登记接收回调和 `Sys_Health_Register_Device` 探针。几个电机可能共用一个控制帧，整组计算和统一发布应遵循组的所有权约定，防止不同调用者互相覆盖槽位。具体型号、参数、组初始化与控制接口见[DJI 电机驱动说明](../../User_File/Device/Peripheral/Motor/DJImotor/dji_motor.md)。

## DMmotor · 核对本机映射与设备模式

`Class_DMMotor` 将命令模式、量程和反馈 ID 绑定到长期实例。`Init` 在本地安装健康探针与反馈回调，使用前须核对设备固件中的模式与量程。同一反馈 ID 上有多台设备时，回调同时核对载荷内电机 ID 及帧长。模式切换以收到目标匹配的应答帧作为确认依据。当前已完成 Debug 构建与主机协议回归，下一步推进电机实机验证。[达妙电机驱动说明](../../User_File/Device/Peripheral/Motor/DMmotor/dm_motor.md)

内置三类电机在初始化时自动注册健康探针，自定义驱动按同一接口接入健康服务。探针运行于状态任务，只做轻量实例状态采样。具体整车闭环表现由业务应用接入后在目标台架验证。[健康服务与应用接入](system_and_apps.md)

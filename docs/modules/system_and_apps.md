# 系统服务、应用策略与任务接入

一次控制计算需要回答三个问题：板载设备是否完成初始化，系统观测是否足够新，本周期的指令能否送入总线。前两项由 System 层发布，应用负责选择控制量和设备安全动作；真正提交 CAN 帧的是总线任务。

## 六项系统服务

### Init 在调度开始前绑定板载驱动

`void System_Init(void);` 先配置 SystemView 并绑定 TIM5 微秒计时，再依次绑定串口、SPI 和 OSPI。它启动 TIM4 和 TIM5，调用 `System_IMU_Configure()` 后初始化 BMI088，随后初始化灯、蜂鸣器、按键、Flash、ADC、电源和 EricTool。只有 BMI088 报告初始化成功才启动陀螺仪 FIFO。末尾置位的 `init_finished` 表示应用回调可以进入分发；判断启动是否有故障仍需调用 `unsigned int System_Get_Init_Errors(void);`。[声明](../../User_File/System/Init/sys_init.h) · [实现](../../User_File/System/Init/sys_init.cpp)

| `Enum_System_Init_Error` 的成员 | 源码中的取值 | 读取方式 |
| --- | --- | --- |
| `SYSTEM_INIT_ERROR_NONE` | `0` | 当前没有登记这三项初始化失败。 |
| `SYSTEM_INIT_ERROR_BMI088` | `1 << 0` | 检查 BMI088 的初始化返回值及其连接。 |
| `SYSTEM_INIT_ERROR_FLASH` | `1 << 1` | 检查外部 Flash 的初始化路径。 |
| `SYSTEM_INIT_ERROR_ADC1` | `1 << 2` | 检查 ADC 启动和电压采样链路。 |

多个失败位可以同时置位，诊断代码应逐位检查。FDCAN 在内核初始化之后、线程创建之前由 `BSP_CAN_ConfigInit()` 绑定，以便使用 RTOS 对象。[启动代码](../../Core/Src/freertos.c)

### Health 发布有时间边界的整车快照

`StatusTask` 是 `Sys_Health_Init()` 和 `Sys_Health_Update()` 的调用者。它按 `SYS_HEALTH_PERIOD_MS` 的 50 ms 周期采集初始化错误、IMU、供电、Flash 和注册电机，随后发布 `Struct_Sys_Health`。快照保留采样时间、状态和原因。例如，IMU 同时看样本时间与诊断发布时间，取较早者计算龄期；一批新的 SPI 恢复或丢样计数通过相邻两次采集的差异触发告警。供电必须有有效的新采样，低于默认 `SYS_HEALTH_MIN_POWER_V` 的 `18.0f` 会进入故障状态。[健康接口与阈值](../../User_File/System/Health/sys_health.h) · [采集与发布](../../User_File/System/Health/sys_health.cpp)

**任务读取。** 调用 `bool Sys_Health_GetSnapshot(Struct_Sys_Health *snapshot);` 并检查返回值。函数在短临界区内复制，再检查 ABI 版本、结构大小、首尾序号及奇偶性。控制任务只需要运动许可时，直接调用 `bool Sys_Health_Is_Safe(void);`。发布端仅在电源为 `HEALTH_OK` 且总体为 `HEALTH_OK` 或 `HEALTH_WARN` 时置位 `Safe_To_Run`。读取端还会核对时间戳方向与 `SYS_HEALTH_STALE_TIMEOUT_US`，当前为六个健康周期，即 300 ms。调试器停住健康任务后，旧许可也会过期。

**外部调试器读取。** `SYS_HEALTH_ABI_VERSION` 当前为 4。先读 `Sequence`；若为奇数，说明写者正准备或正在复制。首值为偶数时读取结构，核对 `ABI_Version`、`ABI_Size` 和 `Sequence_End`，最后重读 `Sequence`。三个序号必须相等且为偶数，整份快照才属于同一次发布。写者先发布奇数，复制数据后先将尾序号置为偶数，最后提交首序号。在多次探针读取之间跨过更新周期时，应丢弃整个样本重读，否则电机计数和设备状态可能来自不同批次。

**电机探针。** 注册入口为 `bool Sys_Health_Register_Motor(Sys_Health_Motor_Probe_t probe, void *context);`。默认 `SYS_HEALTH_MAX_MOTORS` 为 40。返回失败的情形包括空回调、同一回调和上下文重复、注册槽已满。DJI、DM、QD4310 的初始化函数已经注册探针；后续 CAN 回调注册失败时会撤回探针。自有驱动可沿用这个顺序。实例与 `Name` 字符串必须在采集期间保持有效。探针在健康任务中填充 `Struct_Sys_Health_Motor_Sample`，报告总线、反馈 ID、最新反馈时刻、超时阈值和驱动状态。返回 false 时该实例本周期跳过；真正登记的设备若一直没有首帧，应保留有效探针并以 `Feedback_Received` 表达等待，才能在启动窗口结束后报告离线。[三类电机的接入说明](devices.md)

### IMU 集中设置整机参数

`void System_IMU_Configure();` 只构造 `Struct_BMI088_VQF_Config` 并调用 `BSP_BMI088.Set_VQF_Config(config)`。当前工作树用 `0.0005f` 秒积分陀螺仪，用 `0.004f` 秒更新加速度修正，`Zero_Initial_Yaw_On_Reset` 为 false。VQF 的运动零偏和静止零偏估计都已启用。调用位置在 `BSP_BMI088.Init()` 之前。[IMU 接口](../../User_File/System/IMU/sys_imu.h) · [当前整机配置](../../User_File/System/IMU/sys_imu.cpp)

更换传感器或调整整机安装方向时，可在初始化前调用 `Set_Calibration` 和 `Set_Mount_Rotation`，检查各自的布尔返回值。当前整机配置没有调用这两个方法，也没有从 Flash 恢复个体参数。默认加速度仿射阵和安装旋转均为单位阵，固定偏置为零。采用自定义安装后，应以已知方向的静止重力和绕各轴的单轴转动检验符号。[标定、坐标系与采集](devices.md) · [当前驱动声明](../../User_File/Device/Onboard/BMI088/bsp_bmi088.h)

### Callback 按外设实例分发中断

EXTI 和定时器分发先检查 `init_finished`。TIM4 的控制唤醒还检查 `ControlTaskHandle`，避免线程尚未创建就设置标志。TIM5 更新累计溢出次数。SPI2 完成回调依据当前片选端口和引脚判定是不是 BMI088 事务，再由器件状态机处理提前完成、在途和恢复；OSPI2 则有独立的轮询、收、发三个回调入口。接入新器件时应复用对应注册点，把长耗时计算移回任务上下文。[路由声明](../../User_File/System/Callback/callback.h) · [分发实现](../../User_File/System/Callback/callback.cpp)

### Timestamp 把硬件计数延伸为 64 位微秒时间

`SYS_Timestamp` 绑定 TIM5。计数器每微秒加一，`htim5.Init.Period` 为 `3600000000-1`；更新回调每小时累计一次溢出。读取时在短临界区取得溢出次数和计数，如果更新标志已经置位而中断尚未处理，就重读计数并补算一次溢出。这样在回绕点附近也能计算跨周期的龄期。C 模块可调用 `uint64_t SYS_Timestamp_Get_Microsecond(void);`，C++ 代码也可读 `SYS_Timestamp.Get_Now_Microsecond()`。移植时应同步核对时钟、预分频、自动重装值和时间戳乘数。[定时器配置](../../Core/Src/tim.c) · [时间接口](../../User_File/System/Timestamp/sys_timestamp.h) · [溢出处理](../../User_File/System/Timestamp/sys_timestamp.cpp)

### Critical 保留调用前的中断屏蔽状态

`static inline uint32_t SYS_Enter_Critical(void)` 保存 PRIMASK 并屏蔽可屏蔽中断。每条退出路径都应把同一次调用得到的值交回 `static inline void SYS_Exit_Critical(uint32_t primask)`。两侧的内存屏障保护共享数据交接顺序。嵌套调用时，内层无条件打开中断会暴露外层尚未提交的数据。将临界区限制在状态更新或有界复制，退出之后再通知 RTOS、等待总线或调用应用回调。[临界区实现](../../User_File/System/Critical/sys_critical.h)

## 两个由应用主动调用的策略

### PowerControl 用同一比例缩放一组力矩

`PowerControl` 接收同一批电机的目标力矩（N·m）、同轴角速度（rad/s）和功率上限（W），当前 `POWER_CONTROL_MAX_MOTORS` 为 4。从 `Init` 开始，每一周期依次调用 `Set_Input`、`TIM_Calculate_PeriodElapsedCallback`、`Get_Output`。计算会消费这一帧，缺少新输入或输入非法时本轮输出清零。由同一任务拥有对象，或由调用方实现同步。协议单位换算和最终发送由应用负责。[公开接口](../../User_File/Application/PowerControl/power_control.h) · [计算实现](../../User_File/Application/PowerControl/power_control.cpp)

计算先扣除保留功率。静态功耗和与转速绝对值相关的摩擦损耗构成基线；正向机械功率随共同力矩比例一次变化，铜耗随其平方变化。预测超出预算时求解限幅比例，并用同一比例乘各电机的目标力矩，维持请求的力矩分配关系。若可用预算不足以覆盖基线，比例降为零，应用可读取 `budget_below_baseline` 区分这一情形。结构体接口使用 float，实现中的功率累加和求根使用 double。

启用在线辨识后，每个时间对齐的实测功率样本最多调用一次 `Update_Identification`，传入实际力矩与速度。代码从功率中扣掉静态及机械分量，用速度绝对值之和与力矩平方和更新方向遗忘 RLS。回馈工况、非法数或缺乏有效激励会拒绝这次更新。估计超出配置上界时以最近可用系数重建；应用可用 `Get_Model_Coefficients` 查看当前系数，用 `Reset_Identification` 恢复初始值。[RLS 算法契约](algorithms.md)

### SpinMode 转换平移指令并给出相对角速度补偿

`SpinMode` 先用 `Init` 设定对齐零点和模式，再由调用方提供 `Set_theta` 的相对角及 `Set_MoveTarget` 的速度。角度用 rad，平移速度用 m/s，角速度用 rad/s。调用 `TIM_Calculate_PeriodElapsedCallback()` 后再用 `Get_Output()` 取结果。计算扣除零点，将平移指令从旋转平台坐标转换到底盘坐标；三个模式均直通角速度指令，应用负责生成该指令和限幅。[坐标与接口约定](../../User_File/Application/SpinMode/spin_mode.h) · [模式实现](../../User_File/Application/SpinMode/spin_mode.cpp)

在 `SpinMode_GIMBAL_FOLLOW` 模式，`forward` 为零；在 `SpinMode_GIMBAL_LOCK` 与 `SpinMode_CHASSIS_FOLLOW` 模式，它等于输出角速度的负值，单位仍为 rad/s。应先确认速度反馈使用的参考系，避免对同一次底盘转动重复补偿。`Set_WorldTarget` 保存供上层读取的角度，当前平移与角速度计算均不使用它。现有控制任务为应用预留了调用位置。

## 八个线程如何交接工作

下表按实际强实现列出等待点。栈字节数与 CMSIS 优先级见[内存与调度](../architecture/memory_dma_rtos.md)，创建顺序见[系统总览](../architecture/overview.md)。

| 线程与实现 | 何时运行 | 当前已完成的工作与接入位置 |
| --- | --- | --- |
| [BMI088Task](../../User_File/Task/BMI088_Task.cpp) | 无限等待掩码 `0x0003` 中任一线程标志。 | 续传位触发 SPI 服务，有待处理样本时循环解算直到队列为空，再发布健康诊断和姿态遥测。 |
| [ControlTask](../../User_File/Task/Control_Task.cpp) | TIM4 按 1 kHz 设置 `0x0001`，任务阻塞等标志。 | 已实现运动许可检查、CAN 门控和旧指令清理。业务控制和针对具体驱动的失能动作留给应用。 |
| [CanTxTask](../../User_File/Task/Can_Tx_Task.cpp) | 提交事件唤醒；一个内核节拍超时后也会重试。 | 处理总线恢复，分别发送异步与周期帧。设备 API 提交成功只表示请求被接收。 |
| [TransportTask](../../User_File/Task/Transport_Task.cpp) | 各次发送尝试之间用 `osDelay(1)` 让出一个节拍。 | 初始化 USB CDC，绑定从 BMI088 取得的 yaw、pitch、roll 三个通道。发布源和发送尝试各有自己的刷新节奏。 |
| [TIM_1ms_Task](../../User_File/Task/TIM_1ms_Task.cpp) | 按绝对节拍调用 `osDelayUntil`。 | 按固定表分发 1、10、50、128 ms 回调，分别覆盖 Flash 超时、按键、IMU 及 UART 服务、ADC、灯效和温控。 |
| [StatusTask](../../User_File/Task/Status_Task.cpp) | 换算 50 ms 截止时间并调用 `osDelayUntil`；晚点会重新安排下一次期限。 | 更新健康快照，依据状态改变灯效和蜂鸣器。静音只作用于声音。 |
| [InsTask](../../User_File/Task/Ins_Task.cpp) | 无限等待应用线程标志 `0x0001`。 | 当前只留有惯导扩展入口，调度器中的姿态解算由 BMI088Task 承担。 |
| [StorageTask](../../User_File/Task/Storage_Task.cpp) | 被首次调度后调用 `osThreadExit()`。 | 当前没有存储循环；Flash 自动轮询的超时检查由后台定时任务处理。 |

在控制任务里，仅凭存留的 CAN 周期槽或上一次健康快照继续运行，会让设备在状态变化后收到过期目标。应用应先检查本周期许可，再发布新目标；失去许可时关闭运动门控、清理待发指令，并采用驱动可实际提交的安全动作。台架接入示例见[构建与移植指南](../guides/getting_started_and_porting.md)。

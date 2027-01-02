# 中间件算法参考

算法以调用者提供的采样值和时间为输入。首次选型可先在图上按功能定位，然后打开对应头文件核对单位、尺寸和失败约定。下列 8 个示例使用独立的演示参数。持有状态的对象在启动时初始化一次，周期函数交给应用调度。示例中的输出须在调用成功后使用。

![30 个算法按功能与实现形态分组](../../Assets/Architecture/04_algorithm_catalog_map.svg)

## 控制与安全滤波（9 个）

### PID

把目标值与反馈值之差换算为控制输出。按配置周期先更新目标与实测值，再执行一次计算。积分可分离、变速并限幅，微分支路可选微分先行和一阶低通。配置中的前馈按每周期目标增量计算，改变周期也会改变这项的实际效果。对象持有积分和上次误差，循环内重新构造会丢失历史。计算遇到无效输入会提前返回，应用仍要检查样本新鲜度。

该模块有独立编译单元。主类为 `Class_PID`。代表接口为 `void TIM_Calculate_PeriodElapsedCallback()`。

[User_File/Middleware/Algorithm/PID/alg_pid.h](../../User_File/Middleware/Algorithm/PID/alg_pid.h) · [alg_pid.cpp](../../User_File/Middleware/Algorithm/PID/alg_pid.cpp)

```cpp
#include "alg_pid.h"

static Class_PID pid;

void Init_Example_PID()
{
    pid.Init(1.0f, 0.2f, 0.0f, 0.0f, 1.0f, 1.0f, 0.001f);
}

float Step_Example_PID(float reference, float sample)
{
    pid.Set_Target(reference);
    pid.Set_Now(sample);
    pid.TIM_Calculate_PeriodElapsedCallback();
    return pid.Get_Out();
}
```

### ADRC

为二阶对象跟踪位置。独立的 `Class_TD` 可以先把阶跃参考变成连续的位置、速度参考；`Class_Actuator_Lag_Model` 可选串联在控制器限幅输出与观测器输入之间，按执行器一阶惯性时间常数 $\tau_m$ 与纯延迟拍数 $n_d$ 对齐等效施加输入，避免 ESO 将电机响应滞后误判为外扰。控制器以扩张状态观测器估计扰动，再计算受限输出。执行器若在上一周期发生限幅，应把实际施加的输入（或经 `Class_Actuator_Lag_Model` 对齐后的等效输入）传给双参数重载，否则观测器会把执行偏差算作外扰。初始化和数值更新均可失败，调用方应检查返回值。

该模块有独立编译单元。主类为 `Class_LADRC_Second_Order`，配套类包含 `Class_TD`、`Class_LESO_Second_Order` 与 `Class_Actuator_Lag_Model`。代表接口为 `bool TIM_Calculate_PeriodElapsedCallback(float measurement, float applied_input)`。

[User_File/Middleware/Algorithm/ADRC/alg_adrc.h](../../User_File/Middleware/Algorithm/ADRC/alg_adrc.h) · [alg_adrc.cpp](../../User_File/Middleware/Algorithm/ADRC/alg_adrc.cpp)

```cpp
#include "alg_adrc.h"

static Class_LADRC_Second_Order adrc;

bool Init_Example_ADRC(float position)
{
    return adrc.Init(1.0f, 20.0f, 5.0f, 1.0f, 0.001f) && adrc.Reset(position);
}

bool Step_Example_ADRC(float target, float measured, float last_applied, float &result)
{
    adrc.Set_Ref(target);
    if (!adrc.TIM_Calculate_PeriodElapsedCallback(measured, last_applied))
        return false;
    result = adrc.Get_Out();
    return true;
}
```

### ESO

一阶和二阶观测器以测量和上周期实际输入估计未建模扰动。二阶接口同时输出位置、速度和总扰动估计。先用可信的初值复位，再按初始化时的周期递推。带宽、输入增益或步长不合法时，初始化返回失败。状态数量固定，单步不需要缓存整段历史。

该模块有独立编译单元。主类为 `Class_ESO_Second_Order`。代表接口为 `bool Update(float measurement, float applied_input)`。

[User_File/Middleware/Algorithm/ESO/alg_eso.h](../../User_File/Middleware/Algorithm/ESO/alg_eso.h) · [alg_eso.cpp](../../User_File/Middleware/Algorithm/ESO/alg_eso.cpp)

### DOB

用一阶名义模型反算所需输入，减去上一周期真正施加的输入，再用两级低通抑制逆模型放大的噪声。启动时若测量不为零，用 `Reset` 对齐初值。模型及滤波系数在初始化时检查和计算，每次更新只保留必要的标量历史。

该模块有独立编译单元。主类为 `Class_DOB_First_Order`。代表接口为 `bool Init(float gain, float time_constant, float filter_frequency, float d_t = 0.001f)`。

[User_File/Middleware/Algorithm/DOB/alg_dob.h](../../User_File/Middleware/Algorithm/DOB/alg_dob.h) · [alg_dob.cpp](../../User_File/Middleware/Algorithm/DOB/alg_dob.cpp)

### SMC

根据位置和速度误差构造滑模面，用连续饱和边界层限制切换带来的抖动。每步提供参考、测量以及名义模型项，可用 `Get_Surface` 观察进入边界层的情况。初始化检查增益倒数、边界层宽度等参数。周期计算采用固定数量的标量运算。

该模块有独立编译单元。主类为 `Class_SMC`。代表接口为 `bool Init(float surface_coefficient, float k, float eta, float boundary, float gain, float out_max = 0.0f)`。

[User_File/Middleware/Algorithm/SMC/alg_smc.h](../../User_File/Middleware/Algorithm/SMC/alg_smc.h) · [alg_smc.cpp](../../User_File/Middleware/Algorithm/SMC/alg_smc.cpp)

### LQR

在尺寸已知的状态向量上计算全状态反馈。离线求得的增益与状态分量顺序必须一致，输入的上下限使用控制量单位。可通过 `Set_Gain` 更换有限增益，周期内仅作定长矩阵运算和逐分量限幅。读取 `Get_Out` 前检查计算结果。

该模块为仅头文件的定长模板。主类为 `Class_LQR`。代表接口为 `bool TIM_Calculate_PeriodElapsedCallback()`。

[User_File/Middleware/Algorithm/LQR/alg_lqr.h](../../User_File/Middleware/Algorithm/LQR/alg_lqr.h)

```cpp
#include "alg_lqr.h"

static Class_LQR<2, 1> lqr;

bool Init_Example_LQR()
{
    const float gain[] = {2.0f, 0.5f};
    const float lower[] = {-3.0f};
    const float upper[] = {3.0f};
    return lqr.Init(Class_Matrix_f32<1, 2>(gain), Class_Matrix_f32<1, 1>(lower),
                    Class_Matrix_f32<1, 1>(upper));
}

bool Step_Example_LQR(const Class_Matrix_f32<2, 1> &sample, float &result)
{
    lqr.Set_Ref(Class_Matrix_f32<2, 1>());
    lqr.Set_Now(sample);
    if (!lqr.TIM_Calculate_PeriodElapsedCallback())
        return false;
    result = lqr.Get_Out().Data[0];
    return true;
}
```

### MPC

提供两条互补的零堆分配离散线性 MPC 路线，供按时域长度和约束形态选型：

- `Class_MPC`（Conic-TinyMPC 路线）：初始化阶段完成 Riccati 预分解（支持 `double` Cholesky），在线通过双分裂有界 ADMM 迭代求解长时域参考轨迹。支持 1 至 6 个状态、1 至 4 个输入以及 1 至 25 步预测，支持输入盒、状态盒、`L2` 范数球与二阶摩擦锥约束（`Set_Input_Ball` / `Set_Input_Friction_Cone`）。`Is_Converged` 检查容差，周期函数返回值报告是否得到认证可行序列。大尺寸实例请静态放置（如 `.ram_d1_data`）并使用外部 `Struct_Init_Workspace` 重载初始化以控制任务栈水位。
- `Class_MPC_DAQP`（短时域凝聚式对偶有效集路线）：基于 `Class_QP_DAQP` 求解严格凸凝聚 QP，面向 1 至 6 个状态、1 至 4 个输入、1 至 8 步（`Horizon * Control_Dim <= 32`）和最多 80 条不等式/状态耦合/终端约束的高精度实时控制。离线完成 `double` 凝聚 Hessian 预分解，在线以 `O(N)` 伴随递推更新梯度，支持动态状态、参考轨迹及约束上下界/法向更新而无需重分解 Hessian；大尺寸实例同样建议静态放置并传入外部 `Struct_Init_Workspace`。

该模块为仅头文件的定长模板。主类为 `Class_MPC` 与 `Class_MPC_DAQP`。代表接口为 `bool Set_Input_Friction_Cone(uint32_t tangent_mask, int normal_index, float mu)` 与 `bool Set_Stage_Constraint(int slot, int step, const State &c_x, const Input &c_u, float lower, float upper)`。

[User_File/Middleware/Algorithm/MPC/alg_mpc.h](../../User_File/Middleware/Algorithm/MPC/alg_mpc.h) · [alg_mpc_daqp.h](../../User_File/Middleware/Algorithm/MPC/alg_mpc_daqp.h)

```cpp
#include "alg_mpc.h"

static Class_MPC<1, 1, 4> mpc;

bool Init_Example_MPC()
{
    const float a[] = {1.0f}, b[] = {0.1f}, q[] = {1.0f}, r[] = {0.1f};
    const float low[] = {-1.0f}, high[] = {1.0f};
    return mpc.Init(Class_Matrix_f32<1, 1>(a), Class_Matrix_f32<1, 1>(b),
                    Class_Matrix_f32<1, 1>(q), Class_Matrix_f32<1, 1>(r),
                    Class_Matrix_f32<1, 1>(q), Class_Matrix_f32<1, 1>(low),
                    Class_Matrix_f32<1, 1>(high));
}

bool Step_Example_MPC(float sample, float &result)
{
    const float measured[] = {sample};
    mpc.Set_Now(Class_Matrix_f32<1, 1>(measured));
    mpc.Set_Ref(Class_Matrix_f32<1, 1>());
    if (!mpc.TIM_Calculate_PeriodElapsedCallback())
        return false;
    result = mpc.Get_Out().Data[0];
    return true;
}
```

### CBF

对标量一阶或二阶模型，把标称输入限制在由状态边界和执行器限幅决定的区间。若区间为空，调用方需要识别失败并选择适用的降级动作。另有 `Class_CBF_QP`，用定长数组处理最多 4 路输入、8 条软约束，使用输出前须同步检查 `Is_Converged` 与软约束余量。

标量类与定长 QP 模板都在头文件内实现。主类为 `Class_CBF_Scalar`。代表接口为 `bool Filter_First_Order(float u_nom, float x, float drift_f0 = 0.0f)`。

[User_File/Middleware/Algorithm/CBF/alg_cbf.h](../../User_File/Middleware/Algorithm/CBF/alg_cbf.h)

```cpp
#include "alg_cbf.h"

static Class_CBF_Scalar limit;

bool Init_Example_CBF()
{
    return limit.Init_First_Order(-1.0f, 1.0f, 2.0f, 1.0f, -1.0f, 1.0f);
}

bool Step_Example_CBF(float nominal, float position, float &result)
{
    if (!limit.Filter_First_Order(nominal, position))
        return false;
    result = limit.Get_Out();
    return true;
}
```

### Fuzzy

按两个输入的隶属区间对常数后件做双线性插值，超出节点范围时采用边界值。初始化会检查节点严格递增及规则表长度，之后仅保存传入数组的指针。请让节点和规则表覆盖对象的整个运行期。输出数组须能容纳配置中的全部输出，非法调用返回失败且不写结果。

该模块有独立编译单元。主类为 `Class_Fuzzy_Sugeno`。代表接口为 `bool Calculate(float input_1, float input_2, float *out) const`。

[User_File/Middleware/Algorithm/Fuzzy/alg_fuzzy.h](../../User_File/Middleware/Algorithm/Fuzzy/alg_fuzzy.h) · [alg_fuzzy.cpp](../../User_File/Middleware/Algorithm/Fuzzy/alg_fuzzy.cpp)

## 状态估计与信号滤波（9 个）

### Filter/VQF

利用角速度积分，再用重力方向修正姿态并估计陀螺仪零偏。陀螺样本使用 rad/s，加速度样本使用 m/s²，分别按各自的周期和时间顺序送入。两种传感器更新频率可以不同。六轴重力观测无法提供绝对航向。内部维护固定大小的向量和滤波状态，更新会跳过无效向量或模长过小的加速度。

该模块有独立编译单元。主类为 `Class_Filter_VQF`。代表接口为 `void Update_Gyro(const Class_Matrix_f32<3, 1> &gyro)`。

[User_File/Middleware/Algorithm/Filter/VQF/alg_filter_vqf.h](../../User_File/Middleware/Algorithm/Filter/VQF/alg_filter_vqf.h) · [alg_filter_vqf.cpp](../../User_File/Middleware/Algorithm/Filter/VQF/alg_filter_vqf.cpp)

```cpp
#include "alg_filter_vqf.h"

static Class_Filter_VQF vqf;

void Init_Example_VQF()
{
    Struct_VQF_Parameter parameter;
    vqf.Init(parameter, 0.0005f, 0.004f);
}

Class_Quaternion_f32 Step_Example_VQF(const Class_Matrix_f32<3, 1> &gyro,
                                      const Class_Matrix_f32<3, 1> &accel,
                                      bool new_accel)
{
    vqf.Update_Gyro(gyro);
    if (new_accel)
        vqf.Update_Accel(accel);
    return vqf.Get_Quaternion_6D();
}
```

### Filter/EKF

非线性状态及测量模型由应用通过函数指针提供，并分别配置对应雅可比矩阵。固定维数的模板保存先验和后验。先预测，取得实际测量后再修正。测量模型不完整、创新协方差求逆失败或结果非有限时，修正返回失败，保留当前状态与协方差并清零增益。

模板计算全部在头文件中，对应编译单元只引入头文件。主类为 `Class_Filter_EKF`。代表接口为 `bool TIM_Update_PeriodElapsedCallback()`。

[User_File/Middleware/Algorithm/Filter/EKF/alg_filter_ekf.h](../../User_File/Middleware/Algorithm/Filter/EKF/alg_filter_ekf.h) · [alg_filter_ekf.cpp](../../User_File/Middleware/Algorithm/Filter/EKF/alg_filter_ekf.cpp)

### Filter/Kalman

按离散系统矩阵预测状态，再用线性测量修正预测。状态、输入和观测向量的维数由模板约束。无测量时可仅执行预测。更新使用定长矩阵，调用方应处理求逆或有限性检查失败，避免把未修正的结果标成新观测。

模板计算全部在头文件中，对应编译单元只引入头文件。主类为 `Class_Filter_Kalman`。代表接口为 `bool TIM_Update_PeriodElapsedCallback()`。

[User_File/Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.h](../../User_File/Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.h) · [alg_filter_kalman.cpp](../../User_File/Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.cpp)

### RLS

对同一时刻的特征向量和标量观测辨识模型参数。普通更新对全部方向施加遗忘。方向遗忘在满足信息量条件时借助 Cholesky 求解沿激励方向调整协方差。上限由 `RLS_MAX_DIMENSION` 控制，默认源码值为 6。接口使用 float，内部参数与协方差使用 double 定长数组，候选状态通过有限性与正定轻量检查后提交。

该模块有独立编译单元。主类为 `Class_RLS`。代表接口为 `bool Update_Directional(const float *features, float measurement)`。

[User_File/Middleware/Algorithm/RLS/alg_rls.h](../../User_File/Middleware/Algorithm/RLS/alg_rls.h) · [alg_rls.cpp](../../User_File/Middleware/Algorithm/RLS/alg_rls.cpp)

```cpp
#include "alg_rls.h"

static Class_RLS estimator;

bool Init_Example_RLS()
{
    return estimator.Init(2, 0.99f, 10.0f);
}

bool Step_Example_RLS(float x, float observed, float (&parameters)[2])
{
    const float features[] = {x, 1.0f};
    return estimator.Update_Directional(features, observed) &&
           estimator.Get_Parameters(parameters, 2);
}
```

### Filter/AlphaBeta

在常速度模型下，以位置残差同时修正位置和速度。可以给定时间常数或直接给一组固定增益。处理不等间隔测量时传入本次间隔。短时缺测时 `Predict_Position` 可只读外推，不会额外推进状态。无效步长或样本返回失败并保留上一次估计。

该模块有独立编译单元。主类为 `Class_Filter_Alpha_Beta`。代表接口为 `bool Update(float measurement, float d_t)`。

[User_File/Middleware/Algorithm/Filter/AlphaBeta/alg_filter_alpha_beta.h](../../User_File/Middleware/Algorithm/Filter/AlphaBeta/alg_filter_alpha_beta.h) · [alg_filter_alpha_beta.cpp](../../User_File/Middleware/Algorithm/Filter/AlphaBeta/alg_filter_alpha_beta.cpp)

### Filter/IIR

一阶低通 `Class_Filter_IIR_First_Order` 使用匹配极点法。二阶陷波 `Class_Filter_IIR_Second_Order_Notch` 与二阶低通 `Class_Filter_IIR_Second_Order_Low_Pass` 共用直接 I 型 Biquad 核心。前者抑制中心频率附近的窄带振动，后者衰减高频噪声。二阶滤波器在初始化时选择分子系数，运行时使用相同的递推公式，每个实例独立保留两拍输入和两拍输出。

二阶滤波器调用 `Init(f, fs, Q)`。频率单位为 Hz，`f` 为陷波中心频率或低通截止频率，`fs` 为实际采样频率。要求各参数有限、`0 < f < fs / 2` 且 `Q > 0`，无效配置采用直通系数。每次 `Init` 清空历史，首个有限输入或 `Reset(value)` 对齐全部历史并置位 `Get_Initialized_Flag()`。该标志表示已有初值，不能用于判断系数是否直通。

每拍先调用 `Set_Now(x)`，再调 `TIM_Calculate_PeriodElapsedCallback()`，最后读取 `Get_Out()`。非有限输入会被忽略，继续执行回调时仍以最近的有效输入递推。切换测量源时，可用新传感器的首个有效读数调用 `Reset`。

[User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.h](../../User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.h) · [alg_filter_iir.cpp](../../User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.cpp)

### Filter/Frequency

按窗函数构造定阶 FIR 系数，周期更新通过循环缓存对历史样本加权。模板阶数决定系数、历史长度和每次更新的乘加开销。加大阶数前应核对群延迟和最坏执行时间。频带、采样率或窗参数不合法时保持原系数和历史。

头文件承载定长模板，另有编译单元提供非模板实现。主类为 `Class_Filter_Frequency`。代表接口为 `void TIM_Calculate_PeriodElapsedCallback()`。

[User_File/Middleware/Algorithm/Filter/Frequency/alg_filter_frequency.h](../../User_File/Middleware/Algorithm/Filter/Frequency/alg_filter_frequency.h) · [alg_filter_frequency.cpp](../../User_File/Middleware/Algorithm/Filter/Frequency/alg_filter_frequency.cpp)

### Filter/OneEuro

由估计的输入变化速度调整低通截止频率，慢速时抑制抖动，快速时减少滞后。`beta` 随输入的物理单位变化，换单位后应重新确认参数。固定周期更新只维护标量滤波状态，初始化检查参数，首帧与输入对齐。

该模块有独立编译单元。主类为 `Class_Filter_One_Euro`。代表接口为 `void Reset(float value)`。

[User_File/Middleware/Algorithm/Filter/OneEuro/alg_filter_one_euro.h](../../User_File/Middleware/Algorithm/Filter/OneEuro/alg_filter_one_euro.h) · [alg_filter_one_euro.cpp](../../User_File/Middleware/Algorithm/Filter/OneEuro/alg_filter_one_euro.cpp)

### Filter/Polynomial

在窗口末端做多项式最小二乘估计，可读取平滑值和一至三阶时间导数。初始化预生成系数，单步处理定长历史。最大窗口为 33，窗口必须大于所选阶数。`Get_Ready_Flag` 表示已积累真实窗口，启动或复位后的输出应据此区分。

该模块有独立编译单元。主类为 `Class_Filter_Polynomial`。代表接口为 `inline float Get_Second_Derivative() const`。

[User_File/Middleware/Algorithm/Filter/Polynomial/alg_filter_polynomial.h](../../User_File/Middleware/Algorithm/Filter/Polynomial/alg_filter_polynomial.h) · [alg_filter_polynomial.cpp](../../User_File/Middleware/Algorithm/Filter/Polynomial/alg_filter_polynomial.cpp)

## 轨迹、策略与辨识（4 个）

### Policy

`Class_Policy_MLP` 使用两块由调用方提供的工作区完成观测标准化、逐层推理与动作映射，每块工作区至少容纳最宽一层；调用 `Infer()` 后须检查返回值。`Class_Policy_GRU` 按 PyTorch GRUCell 约定单步更新，隐藏状态占 `H` 个 `float`，独立工作区至少占 `3 * H` 个 `float`；新序列开始时调用 `Reset()`，仅整步有效时提交新状态。两者均要求权重数组在运行期只读有效。

该模块有独立编译单元。主类为 `Class_Policy_MLP` 与 `Class_Policy_GRU`。代表接口为 `bool Infer(const float *obs, uint16_t obs_dim, float *action, uint16_t action_dim) const` 与 `bool Step(const float *input, uint16_t input_dim, float *hidden_out = nullptr)`。

[User_File/Middleware/Algorithm/Policy/alg_policy.h](../../User_File/Middleware/Algorithm/Policy/alg_policy.h) · [alg_policy.cpp](../../User_File/Middleware/Algorithm/Policy/alg_policy.cpp) · [权重导出工具](../../tools/export_policy_weights.py)

### SysID

`Class_SysID_Excitation` 提供 16 位 Galois PRBS 序列及线性、对数升频扫频。`Init_PRBS()` 的分频参数决定每位保持的拍数；`Init_Chirp()` 要求起止频率满足 `0 < f0 ≤ f1 < 0.45 / dt`（单位 Hz）。初始化成功后调用 `Start()` 并每拍执行 `Step()`，首拍对应零时刻，到期或 `Stop()` 后输出归零。

该模块有独立编译单元。主类为 `Class_SysID_Excitation`。代表接口为 `float Step()`。

[User_File/Middleware/Algorithm/SysID/alg_sysid_excitation.h](../../User_File/Middleware/Algorithm/SysID/alg_sysid_excitation.h) · [alg_sysid_excitation.cpp](../../User_File/Middleware/Algorithm/SysID/alg_sysid_excitation.cpp) · [命令限幅与黑匣子采样](system_and_apps.md)

### Trajectory

单轴规划器同时限制速度、加速度和加加速度，接受位置或速度目标。先用当前位置和运动状态复位，再按配置周期推进。内部以 double 计算分段时间和积分，公开结果为 float。检查返回状态。新轨迹候选失败时不应将旧轨迹的输出解释为新目标已生效。

该模块有独立编译单元。主类为 `Class_Trajectory`。代表接口为 `Enum_Trajectory_Status TIM_Calculate_PeriodElapsedCallback()`。

[User_File/Middleware/Algorithm/Trajectory/alg_trajectory.h](../../User_File/Middleware/Algorithm/Trajectory/alg_trajectory.h) · [alg_trajectory.cpp](../../User_File/Middleware/Algorithm/Trajectory/alg_trajectory.cpp)

### Slope

按每次回调允许的增长量和减小量逐步接近目标。实测优先模式仅在测量已沿预期方向走得更远时把它作为起点。步长以每次调用为单位，改变调用频率会改变实际斜率。输入无效时保持已有输出。

该模块有独立编译单元。主类为 `Class_Slope`。代表接口为 `void Init(float increase_value, float decrease_value, Enum_Slope_First slope_first = Slope_First_REAL)`。

[User_File/Middleware/Algorithm/Slope/alg_slope.h](../../User_File/Middleware/Algorithm/Slope/alg_slope.h) · [alg_slope.cpp](../../User_File/Middleware/Algorithm/Slope/alg_slope.cpp)

## 数学内核与通用容器（8 个）

### QP

定长严格凸二次规划求解器，采用 DAQP 对偶有效集架构。模板支持 1 至 32 维变量与 1 至 80 条一般线性约束，覆盖简单变量界、一般双边线性不等式及等式约束，适用于力分配、约束控制与凝聚式短时域 MPC。对外提供 `float`（`Class_Matrix_f32`）与 `*_Double` 双接口，内部全程使用 `double` 执行紧凑上三角 Cholesky 预分解、活动集 LDLᵀ 增量更新、热启动与原坐标完整 KKT 核验（含逐行原始可行性、不等式乘子非负、互补松弛、梯度平稳性及单精度范围检查）；硬迭代上限为 128，不执行动态内存分配。高维实例（`Var_Dim >= 23`）在编译期要求传入外部 `Struct_Init_Workspace` 以控制任务栈水位。

该模块为仅头文件的定长模板。主类为 `Class_QP_DAQP`。代表接口为 `bool Solve(const Vector &linear_term)`。

[User_File/Middleware/Algorithm/QP/alg_qp_daqp.h](../../User_File/Middleware/Algorithm/QP/alg_qp_daqp.h)

### Matrix

模板对象内直接保存行数乘列数个 float，矩阵乘法的维数在编译时决定。方阵求逆按各行尺度选择主元，并检查中间值是否有限。失效时返回零矩阵。显式传入成功标志，随后才能把逆矩阵用于估计或反馈。

头文件承载定长模板，另有编译单元提供非模板实现。主类为 `Class_Matrix_f32`。代表接口为 `inline bool Is_Finite() const`。

[User_File/Middleware/Algorithm/Matrix/alg_matrix.h](../../User_File/Middleware/Algorithm/Matrix/alg_matrix.h) · [alg_matrix.cpp](../../User_File/Middleware/Algorithm/Matrix/alg_matrix.cpp)

```cpp
#include "alg_matrix.h"

bool Transform_Example(const Class_Matrix_f32<2, 2> &basis,
                       const Class_Matrix_f32<2, 1> &sample,
                       Class_Matrix_f32<2, 1> &result)
{
    bool success = false;
    const Class_Matrix_f32<2, 2> inverse = basis.Get_Inverse(&success);
    if (!success)
        return false;
    result = inverse * sample;
    return result.Is_Finite();
}
```

### Quaternion

用四个浮点分量表达姿态，支持四元数乘法及向旋转矩阵、轴角、欧拉角的换算。复合旋转时保留四元数形式，展示时再取欧拉角。接近俯仰直角时，航向与滚转无法分别稳定表述。运算的矩阵维数固定。

该模块有独立编译单元。主类为 `Class_Quaternion_f32`。代表接口为 `inline Class_Matrix_f32<3, 1> Get_Euler_Angle() const`。

[User_File/Middleware/Algorithm/Quaternion/alg_quaternion.h](../../User_File/Middleware/Algorithm/Quaternion/alg_quaternion.h) · [alg_quaternion.cpp](../../User_File/Middleware/Algorithm/Quaternion/alg_quaternion.cpp)

### Complex

实部和虚部各用一个 `float`。复数除法、原地除法和求逆共用同一套计算，乘积与模平方使用 `double` 中间量，避免极小值平方下溢或极大值平方上溢。非零除数按实际值计算，例如 `1 / (0.0005 + 0i)` 约为 `2000 + 0i`。除数为零或商超出 `float` 有限范围时，实部和虚部都返回 `NaN`，送入控制计算前可用 `Is_Finite()` 判断。

`Get_Rotation_Matrix()` 只取复数的方向，正虚轴始终对应逆时针旋转 90°。零向量没有方向，沿用单位阵。

该模块有独立编译单元。主类为 `Class_Complex_f32`。代表接口为 `inline Class_Complex_f32 Get_Conjugate() const`。

[User_File/Middleware/Algorithm/Complex/alg_complex.h](../../User_File/Middleware/Algorithm/Complex/alg_complex.h) · [alg_complex.cpp](../../User_File/Middleware/Algorithm/Complex/alg_complex.cpp)

### Basic

提供字节序、求和、数值映射、限幅和标量有效性检查。`Basic_Math_Is_Invalid_Float` 按 IEEE-754 指数位识别 NaN 和无穷大，允许零与次正规有限数通过（需要防止除零的位置由各自模块使用显式阈值保护）。标量路径无需保存历史，数组求和的开销取决于传入长度。

该模块有独立编译单元。代表接口为 `bool Basic_Math_Is_Invalid_Float(float x)`。

[User_File/Middleware/Algorithm/Basic/alg_basic.h](../../User_File/Middleware/Algorithm/Basic/alg_basic.h) · [alg_basic.cpp](../../User_File/Middleware/Algorithm/Basic/alg_basic.cpp)

### FSM

用固定状态表保存各状态的启用标志及停留计数。每次周期调用仅给当前状态计数，转移条件由业务显式给出。初始化和切换入口会校验状态编号小于模板容量（越界初始化默认回落到 0，越界切换直接忽略）。

模板计算全部在头文件中，对应编译单元只引入头文件。主类为 `Class_FSM`。代表接口为 `inline void Set_Status(uint8_t Next_Status_serial)`。

[User_File/Middleware/Algorithm/FSM/alg_fsm.h](../../User_File/Middleware/Algorithm/FSM/alg_fsm.h) · [alg_fsm.cpp](../../User_File/Middleware/Algorithm/FSM/alg_fsm.cpp)

### Queue

定长环形数组按 FIFO 顺序读写。队满时 `Push` 直接返回。空队列调用 `Pop`、`Get_Front` 或 `Get_Rear` 均返回默认构造的值。调用者若要区分空队列和实际存入的默认值，应先检查 `Get_Length`。对象没有跨中断或跨线程的同步机制，调用方须约定唯一所有者或另行保护。

模板计算全部在头文件中，对应编译单元只引入头文件。主类为 `Class_Queue`。代表接口为 `inline void Push(const Type &data)`。

[User_File/Middleware/Algorithm/Queue/alg_queue.h](../../User_File/Middleware/Algorithm/Queue/alg_queue.h) · [alg_queue.cpp](../../User_File/Middleware/Algorithm/Queue/alg_queue.cpp)

### Pulse

按表逐项判断本次毫秒计数是否整除回调周期，命中即在当前任务上下文调用。表长决定每拍遍历次数。周期为 0 或函数指针为空时跳过该行。第 0 拍执行所有启用项，同拍到期的回调按表中顺序运行。耗时回调会拖迟同一表中后续处理。见[板载与应用周期表](../../User_File/Task/TIM_1ms_Task.cpp)。

该模块有独立编译单元。代表接口为 `void Pulse_Dispatch(const PulseEntry_t *entries, size_t entry_count, uint32_t tick_ms)`。

[User_File/Middleware/Algorithm/Pulse/alg_pulse.h](../../User_File/Middleware/Algorithm/Pulse/alg_pulse.h) · [alg_pulse.cpp](../../User_File/Middleware/Algorithm/Pulse/alg_pulse.cpp)

返回[文档首页](../index.md)，或参阅[系统服务与应用接入](system_and_apps.md)。

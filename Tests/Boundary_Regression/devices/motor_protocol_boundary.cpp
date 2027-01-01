#include "dji_motor.h"
#include "dm_motor.h"
#include "qd4310.h"
#include "sys_critical.h"
#include "sys_health.h"
#include "sys_init.h"
#include "sys_timestamp.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static FDCAN_HandleTypeDef bus = {1};
static FDCAN_HandleTypeDef other_bus = {2};
static uint64_t now_us = 1000;
static uint32_t interrupt_mask;
static unsigned int sent;
static unsigned int discarded;
static Struct_CAN_Tx_Msg last_frame;
static int failures;
Audit_Clock SYS_Timestamp;

struct Binding
{
    FDCAN_HandleTypeDef *bus;
    uint32_t id;
    CAN_RxCallback_t receive;
    void *context;
};

static Binding receivers[16];
static unsigned int receiver_count;
static void check(bool condition, const char *message)
{
    if (!condition)
    {
        fprintf(stderr, "FAIL %s\n", message);
        ++failures;
    }
}

uint32_t SYS_Enter_Critical(void)
{
    const uint32_t saved = interrupt_mask;
    interrupt_mask = 1;
    return saved;
}

void SYS_Exit_Critical(uint32_t saved) { interrupt_mask = saved; }
uint64_t SYS_Timestamp_Get_Microsecond(void) { return now_us; }

bool BSP_CAN_RegisterCallback(uint32_t id, FDCAN_HandleTypeDef *handle, CAN_RxCallback_t callback, void *context)
{
    if (receiver_count >= 16 || callback == NULL || handle == NULL)
    {
        return false;
    }
    receivers[receiver_count++] = {handle, id, callback, context};
    return true;
}

unsigned int System_Get_Init_Errors(void) { return 0; }

static bool capture(const Struct_CAN_Tx_Msg *frame)
{
    if (frame == NULL || frame->hfdcan == NULL || frame->len == 0 || frame->len > 8)
    {
        return false;
    }
    last_frame = *frame;
    ++sent;
    return true;
}

bool CAN_Tx_Submit(const Struct_CAN_Tx_Msg *frame) { return capture(frame); }
bool CAN_Tx_SubmitMotion(const Struct_CAN_Tx_Msg *frame) { return capture(frame); }
bool CAN_Tx_Perform(const Struct_CAN_Tx_Msg *frame) { return capture(frame); }
bool CAN_Tx_PerformStamped(const Struct_CAN_Tx_Msg *frame, uint64_t) { return capture(frame); }
bool CAN_Tx_PerformSafe(const Struct_CAN_Tx_Msg *frame) { return capture(frame); }
void BSP_CAN_DiscardPendingSlot(FDCAN_HandleTypeDef *, uint32_t) { ++discarded; }

static void deliver(FDCAN_HandleTypeDef *handle, uint32_t id, uint8_t *data, uint32_t len)
{
    for (unsigned int i = 0; i < receiver_count; ++i)
    {
        if (receivers[i].bus == handle && receivers[i].id == id)
        {
            receivers[i].receive(handle, id, data, len, receivers[i].context);
        }
    }
}

static Struct_Sys_Health_Device read_motor_health(uint32_t feedback_id)
{
    Sys_Health_Update();
    Struct_Sys_Health snapshot = {};
    check(Sys_Health_GetSnapshot(&snapshot), "system health publishes a consistent snapshot");
    for (uint32_t i = 0; i < snapshot.Device_Count; ++i)
    {
        if (snapshot.Device[i].Type == HEALTH_DEVICE_MOTOR &&
            snapshot.Device[i].Id == feedback_id && snapshot.Device[i].Bus == &bus)
        {
            return snapshot.Device[i];
        }
    }
    check(false, "registered motor appears in system health");
    return {};
}

static void check_deadline(uint32_t feedback_id)
{
    now_us += 100000;
    const Struct_Sys_Health_Device at_deadline = read_motor_health(feedback_id);
    check(at_deadline.Enabled && at_deadline.Health.State == HEALTH_OK &&
          at_deadline.Health.Data_Age_ms == 100, "system health accepts feedback at exactly 100 ms");
    ++now_us;
    const Struct_Sys_Health_Item stale = read_motor_health(feedback_id).Health;
    check(stale.State == HEALTH_OFFLINE && (stale.Reason & HEALTH_REASON_STALE) != 0,
          "system health reports a stale motor one microsecond beyond its deadline");
}

static Struct_DJIMotor_Init_Config dji_config(FDCAN_HandleTypeDef *handle, uint8_t id)
{
    Struct_DJIMotor_Init_Config config = {};
    config.hfdcan = handle;
    config.can_id = id;
    config.motor_type = DJI_MOTOR_TYPE_M3508;
    return config;
}

static void test_dji()
{
    static Class_DJIMotor motor;
    static Class_DJIMotor_Group group;
    Struct_DJIMotor_Init_Config config = dji_config(&bus, 1);
    check(motor.Init(config) && group.Init(&motor), "DJI registers and obtains a group");
    uint8_t feedback[8] = {0x1F, 0xFF, 0xFF, 0xFE, 0x80, 0, 33, 0};
    deliver(&bus, 0x201, feedback, 7);
    check(!motor.online, "DJI rejects short feedback before reading the last field");
    feedback[0] = 0x20;
    deliver(&bus, 0x201, feedback, 8);
    check(!motor.online, "DJI rejects an out-of-range encoder");
    feedback[0] = 0x1F;
    deliver(&bus, 0x201, feedback, 8);
    check(motor.online && motor.feedback.encoder == 8191 && motor.feedback.current_raw == -32768 &&
          motor.feedback.temperature == 33 && motor.feedback.rotor_speed < 0.0f, "DJI decodes big-endian signed feedback");
    check(group.Control(1.0e6f) && last_frame.id == 0x200 && last_frame.data[0] == 0x40 &&
          last_frame.data[1] == 0, "DJI positive extreme saturates at 16384");
    check(group.Control(NAN) && last_frame.data[0] == 0 && last_frame.data[1] == 0, "DJI maps a non-finite final command to zero");
    const uint64_t timestamp = motor.Get_Last_Feedback_Timestamp_Us();
    now_us = timestamp + 20000;
    check(group.Control(-1.0e6f) && last_frame.data[0] == 0xC0 && last_frame.data[1] == 0, "DJI includes the feedback deadline");
    ++now_us;
    check(!group.Control(100.0f) && !motor.online && last_frame.data[0] == 0 && last_frame.data[1] == 0,
          "DJI clears the command one microsecond beyond the deadline");
    deliver(&bus, 0x201, feedback, 8);
    check(motor.Disable() && !group.Control(42.0f) && last_frame.data[1] == 0, "DJI remains disabled after fresh feedback");
    motor.Enable();
    check(group.Control(42.0f) && last_frame.data[1] == 42, "DJI re-enables using fresh feedback");
}

static void test_qdrive()
{
    static QD4310_t motor = {};
    check(!QD4310_Init(&motor, 8, &bus) && !QD4310_Init(&motor, 15, &bus) && !QD4310_Init(&motor, 16, &bus),
          "QDrive limits instance IDs to the documented local subset 0 through 7");
    check(QD4310_Init(&motor, 7, &bus), "QDrive registers a node");
    uint8_t feedback[8] = {1, 0, 0x01, 0x80, 0xFF, 0x7F, 0xFF, 0xFF};
    deliver(&bus, 0x507, feedback, 7);
    check(!motor.feedback_received, "QDrive ignores short feedback");
    deliver(&bus, 0x507, feedback, 8);
    check(motor.feedback_received && motor.enabled && motor.current == -10.0f &&
          motor.speed == 1000.0f && fabsf(motor.angle - QD4310_TWO_PI) < 0.00001f, "QDrive reads signed and unsigned little-endian endpoints");
    check(QD4310_SetAngle(&motor, 100.0f) && last_frame.data[0] == QD4310_CMD_ANGLE &&
          last_frame.data[1] == 0xFF && last_frame.data[2] == 0xFF, "QDrive retains the unsigned full-scale angle bit pattern");
    check(QD4310_SetSpeed(&motor, -1.0e6f) && last_frame.data[1] == 1 && last_frame.data[2] == 0x80,
          "QDrive clamps and serializes a negative target");
    const unsigned int before = sent;
    check(!QD4310_SetCurrent(&motor, NAN) && !QD4310_SetStepAngle(&motor, INFINITY) && sent == before,
          "QDrive rejects non-finite targets before publication");
    const unsigned int before_discard = discarded;
    check(QD4310_Disable(&motor) && last_frame.data[0] == QD4310_CMD_DISABLE && discarded == before_discard + 1,
          "QDrive discards the prior slot when submitting disable");
    check(QD4310_Enable(&motor) && last_frame.data[0] == QD4310_CMD_ENABLE && discarded == before_discard + 2,
          "QDrive discards the prior slot when submitting enable");
    check_deadline(0x507);
}

static void test_dm()
{
    static Class_DMMotor motor;
    check(motor.Init(&bus, 2, 0x19, DM_MODE_FORCE_POSITION), "DM registers a configured node");
    uint8_t feedback[8] = {0x12, 0xFF, 0xFF, 0x00, 0x0F, 0xFF, 27, 28};
    deliver(&bus, 0x19, feedback, 7);
    check(read_motor_health(0x19).Health.State == HEALTH_STARTING, "DM ignores short feedback");
    feedback[0] = 0x13;
    deliver(&bus, 0x19, feedback, 8);
    check(read_motor_health(0x19).Health.State == HEALTH_STARTING, "DM ignores another node sharing its receive ID");
    feedback[0] = 0x12;
    deliver(&bus, 0x19, feedback, 8);
    check(motor.feedback.position == 12.5f && motor.feedback.velocity == -30.0f &&
          motor.feedback.torque == 10.0f && motor.feedback.rotor_temperature == 28,
          "DM decodes 16-bit position and two 12-bit fields");
    motor.SetForcePosition(1.0f, 1.0e6f, -2.0f);
    const uint8_t expected[8] = {0, 0, 0x80, 0x3F, 0x10, 0x27, 0, 0};
    check(last_frame.id == 0x302 && last_frame.len == 8 && memcmp(last_frame.data, expected, 8) == 0,
          "DM uses little-endian float and bounded unsigned force-position limits");
    motor.SetMIT(-999.0f, 999.0f, -1.0f, -1.0f, 999.0f);
    const uint8_t mit_expected[8] = {0, 0, 0xFF, 0xF0, 0, 0, 0x0F, 0xFF};
    check(last_frame.id == 2 && memcmp(last_frame.data, mit_expected, 8) == 0, "DM MIT packs independently saturated 12-bit fields");
    const unsigned int before = sent;
    motor.SetSpeed(NAN);
    motor.SetTorque(INFINITY);
    check(sent == before, "DM rejects non-finite float and MIT commands");
    const unsigned int before_discard = discarded;
    check(motor.Disable() && last_frame.id == 0x302 && last_frame.data[7] == 0xFD &&
          discarded == before_discard + 4, "DM discards all mode slots and addresses disable in its selected mode");
    check(motor.Enable() && last_frame.id == 0x302 && last_frame.data[7] == 0xFC, "DM addresses enable in its selected mode");
    check_deadline(0x19);

    // 验证反向安装下位置速度模式仅翻转目标位置，速度限幅保持非负幅值。
    static Class_DMMotor reversed_motor;
    check(reversed_motor.Init(&other_bus, 3, 0x1A, DM_MODE_POSITION_SPEED, true),
          "DM reversed node initializes");
    reversed_motor.SetPositionSpeed(1.5f, 2.5f);
    float encoded_pos = 0.0f;
    float encoded_vel = 0.0f;
    memcpy(&encoded_pos, &last_frame.data[0], sizeof(encoded_pos));
    memcpy(&encoded_vel, &last_frame.data[4], sizeof(encoded_vel));
    check(last_frame.id == 0x103 && encoded_pos == -1.5f && encoded_vel == 2.5f,
          "DM reversed SetPositionSpeed negates position while keeping velocity limit non-negative");
}

static void test_dji_subnormal_spindown_and_health_hysteresis()
{
    static Class_DJIMotor gm6020;
    static Class_DJIMotor_Group gm_group;
    Struct_DJIMotor_Init_Config config = {};
    config.hfdcan = &other_bus;
    config.can_id = 4;
    config.motor_type = DJI_MOTOR_TYPE_GM6020;
    config.control_mode = DJI_MOTOR_CONTROL_CURRENT;
    config.close_loop = DJI_MOTOR_SPEED_LOOP;
    config.outer_loop = DJI_MOTOR_SPEED_LOOP;
    config.speed_pid.K_P = 500.0f;
    config.speed_pid.Out_Max = 16000.0f;
    config.speed_pid.D_T = 0.001f;
    config.feedback_timeout_ms = 50;
    check(gm6020.Init(config) && gm_group.Init(&gm6020), "GM6020 speed-loop instance registers");

    // 先馈入非零转速，再持续馈入 0 rpm 超过 700 帧使一阶低通进入 IEEE-754 次正规区间。
    uint8_t spin_fb[8] = {0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 30, 0};
    deliver(&other_bus, 0x208, spin_fb, 8);
    uint8_t stop_fb[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 30, 0};
    for (int i = 0; i < 700; ++i)
    {
        now_us += 1000;
        deliver(&other_bus, 0x208, stop_fb, 8);
    }
    check(gm_group.Control(2.0f), "GM6020 publishes command after subnormal spin-down");
    const int16_t cmd_raw = (int16_t) (((uint16_t) last_frame.data[6] << 8) | last_frame.data[7]);
    check(cmd_raw > 500, "GM6020 speed PID stays responsive instead of deadlocking on subnormal speed");

    // 验证离线后首次恢复滞回周期中，Online/Offline 计数与发布的 Device State 保持一致。
    now_us += 60000;
    Sys_Health_Update();
    Struct_Sys_Health snap = {};
    check(Sys_Health_GetSnapshot(&snap), "health snapshot available after GM6020 timeout");
    const uint32_t offline_before = snap.Offline_Device_Count;

    now_us += 1000;
    deliver(&other_bus, 0x208, stop_fb, 8);
    Sys_Health_Update();
    check(Sys_Health_GetSnapshot(&snap), "health snapshot available on first recovery hysteresis check");
    bool found_recovering_offline = false;
    for (uint32_t i = 0; i < snap.Device_Count; ++i)
    {
        if (snap.Device[i].Bus == &other_bus && snap.Device[i].Id == 0x208)
        {
            found_recovering_offline = snap.Device[i].Health.State == HEALTH_OFFLINE &&
                                       (snap.Device[i].Health.Reason & HEALTH_REASON_RECOVERING) != 0U;
        }
    }
    check(found_recovering_offline && snap.Offline_Device_Count == offline_before,
          "device recovery hysteresis keeps offline device count consistent with published offline state");
}

struct Mock_Generic_Device
{
    const char *Name;
    Enum_Sys_Health_Device_Type Type;
    uint32_t Id;
    uint64_t Last_Us;
    uint64_t Timeout_Us;
    bool Received;
    bool Fault;
    bool Optional;
};

static bool mock_generic_probe(void *context, Struct_Sys_Health_Device_Sample *sample)
{
    const Mock_Generic_Device *dev = (const Mock_Generic_Device *) context;
    if (dev == nullptr || sample == nullptr)
    {
        return false;
    }
    sample->Name = dev->Name;
    sample->Type = dev->Type;
    sample->Bus = nullptr;
    sample->Id = dev->Id;
    sample->Last_Feedback_us = dev->Last_Us;
    sample->Feedback_Timeout_us = dev->Timeout_Us;
    sample->Feedback_Received = dev->Received;
    sample->Enabled = dev->Received;
    sample->Device_Fault = dev->Fault;
    sample->Optional = dev->Optional;
    return true;
}

static void test_generic_and_optional_devices()
{
    // 独立的非电机通用设备测试：校验 Optional=true 辅助设备离线只降级到 WARN 且保留单设备 OFFLINE/FAULT。
    Mock_Generic_Device vision = {"Vision", HEALTH_DEVICE_COMM, 1U, 0U, 50000U, false, false, true};
    Mock_Generic_Device rc = {"RC", HEALTH_DEVICE_REMOTE, 2U, now_us, 50000U, true, false, false};

    check(Sys_Health_Register_Device(mock_generic_probe, &vision), "optional non-motor device registers");
    check(!Sys_Health_Register_Device(mock_generic_probe, &vision), "duplicate generic device registration rejected");
    check(Sys_Health_Register_Device(mock_generic_probe, &rc), "critical non-motor device registers");

    // 仅看这两个新设备的发布字段、类别与故障标志（其他已注册电机处于离线态，下面通过单设备状态与注销验证）。
    Sys_Health_Update();
    Struct_Sys_Health snap = {};
    check(Sys_Health_GetSnapshot(&snap), "snapshot valid after generic device registration");

    bool found_vision = false;
    bool found_rc = false;
    for (uint32_t i = 0; i < snap.Device_Count; ++i)
    {
        if (snap.Device[i].Name != nullptr && strcmp(snap.Device[i].Name, "Vision") == 0)
        {
            found_vision = snap.Device[i].Type == HEALTH_DEVICE_COMM &&
                           snap.Device[i].Optional &&
                           snap.Device[i].Health.State == HEALTH_STARTING;
        }
        if (snap.Device[i].Name != nullptr && strcmp(snap.Device[i].Name, "RC") == 0)
        {
            found_rc = snap.Device[i].Type == HEALTH_DEVICE_REMOTE &&
                       !snap.Device[i].Optional &&
                       snap.Device[i].Health.State == HEALTH_OK;
        }
    }
    check(found_vision && found_rc, "generic non-motor devices report type, optional flag, and initial state");

    // 模拟辅助设备收到帧后自报内部故障（Device_Fault），验证其记入 HEALTH_REASON_DEVICE_FAULT 且仍计为在线。
    vision.Received = true;
    vision.Last_Us = now_us;
    vision.Fault = true;
    Sys_Health_Update();
    check(Sys_Health_GetSnapshot(&snap), "snapshot valid after optional device fault");
    bool vision_faulted = false;
    for (uint32_t i = 0; i < snap.Device_Count; ++i)
    {
        if (snap.Device[i].Name != nullptr && strcmp(snap.Device[i].Name, "Vision") == 0)
        {
            vision_faulted = snap.Device[i].Health.State == HEALTH_FAULT &&
                             (snap.Device[i].Health.Reason & HEALTH_REASON_DEVICE_FAULT) != 0U;
        }
    }
    check(vision_faulted, "generic device fault reports HEALTH_REASON_DEVICE_FAULT");

    check(Sys_Health_Unregister_Device(mock_generic_probe, &vision) &&
          Sys_Health_Unregister_Device(mock_generic_probe, &rc) &&
          !Sys_Health_Unregister_Device(mock_generic_probe, &rc),
          "generic devices unregister cleanly");
}

static void dm_initial_mode()
{
    static Class_DMMotor motor;
    const unsigned int before = receiver_count;
    const bool initialized = motor.Init(&other_bus, 1, 0x13, (Enum_DMMotor_Mode) 5);
    fprintf(stdout, "DM initial mode=5 initialized=%d\n", (int) initialized);
    check(!initialized && receiver_count == before, "DM rejects an unimplemented initial mode before registering");
    if (initialized)
    {
        check(motor.Disable(), "DM command reaches the capture stub");
        fprintf(stdout, "DM invalid setup produced management id=0x%03x\n", (unsigned int) last_frame.id);
    }
}

static void dji_single_outer_loop()
{
    static Class_DJIMotor motor;
    static Class_DJIMotor at_startup;
    static Class_DJIMotor_Group group;
    Struct_DJIMotor_Init_Config config = dji_config(&other_bus, 2);
    config.close_loop = DJI_MOTOR_SPEED_LOOP | DJI_MOTOR_ANGLE_LOOP;
    config.outer_loop = DJI_MOTOR_SPEED_LOOP;
    config.speed_pid.D_T = 0.001f;
    config.angle_pid.D_T = 0.001f;
    check(motor.Init(config) && group.Init(&motor), "DJI initializes a valid cascaded configuration");
    uint8_t feedback[8] = {};
    deliver(&other_bus, 0x202, feedback, 8);
    check(group.Control(42.0f) && last_frame.data[3] == 0, "zero gains yield zero command in speed control");
    const Enum_DJIMotor_Loop selection = (Enum_DJIMotor_Loop) config.close_loop;
    motor.Set_Outer_Loop(selection);
    check(group.Control(42.0f), "DJI can still publish after a rejected selection");
    fprintf(stdout, "DJI composite selector output=%u (expected 0)\n", (unsigned int) last_frame.data[3]);
    check(last_frame.data[2] == 0 && last_frame.data[3] == 0, "DJI preserves the valid single control loop");
    config.hfdcan = &bus;
    config.can_id = 5;
    config.outer_loop = selection;
    check(!at_startup.Init(config), "DJI rejects a composite outer-loop selector during initialization");
}

int main(int argc, char **argv)
{
    if (argc == 1)
    {
        Sys_Health_Init();
        test_dji();
        test_qdrive();
        test_dm();
        test_dji_subnormal_spindown_and_health_hysteresis();
        test_generic_and_optional_devices();
    }
    else if (argc == 2 && strcmp(argv[1], "--strict-402") == 0) { dm_initial_mode(); }
    else if (argc == 2 && strcmp(argv[1], "--strict-403") == 0) { dji_single_outer_loop(); }
    else { return 2; }
    check(interrupt_mask == 0, "interrupt mask restored after device operations");
    return failures == 0 ? 0 : 1;
}

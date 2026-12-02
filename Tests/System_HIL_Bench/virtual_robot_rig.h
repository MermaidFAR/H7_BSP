#ifndef VIRTUAL_ROBOT_RIG_H
#define VIRTUAL_ROBOT_RIG_H

#include "dji_motor.h"
#include "dm_motor.h"
#include "power_control.h"
#include "qd4310.h"
#include "spin_mode.h"
#include "sys_health.h"
#include "virtual_hal.h"

#include <array>
#include <cstdint>

struct RigCommand
{
    SpinMode_e mode = SpinMode_GIMBAL_FOLLOW;
    float vx = 0.9f;
    float vy = 0.1f;
    float vw = 0.5f;
    float theta = 0.0f;
    float budget_w = 80.0f;
};

// 每个进程使用一台测试架，电机探针和总线回调指向该实例中的驱动对象。
class VirtualRobotRig
{
public:
    VirtualRobotRig() = default;
    VirtualRobotRig(const VirtualRobotRig &) = delete;
    VirtualRobotRig &operator=(const VirtualRobotRig &) = delete;

    bool init();
    void step();

    static constexpr float baseline_friction = 0.08f;
    static constexpr float baseline_copper = 0.30f;
    static constexpr float true_friction = 0.18f;
    static constexpr float true_copper = 0.75f;
    static constexpr float static_power_w = 4.0f;
    static constexpr float raw_per_nm = 1800.0f;

    RigCommand command;
    std::array<bool, 8> feedback_enabled{true,true,true,true,true,true,true,true};
    bool health_updates = true;
    bool identification_enabled = false;
    uint64_t step_count = 0;

    SpinOutput_t spin_output{};
    std::array<float, 4> wheel_target{};
    // 下标依次对应四台 DJI、两台达妙、两台 QDrive。线上目标单位依次为牛米、弧度每秒、转每分。
    std::array<float, 8> wire_target{};
    std::array<uint64_t, 8> wire_updated_us{};
    std::array<float, 8> driver_feedback_speed{};

    PowerControlInput_t power_input{};
    PowerControlOutput_t power_output{};
    float friction_used = baseline_friction;
    float copper_used = baseline_copper;
    float friction_estimate = baseline_friction;
    float copper_estimate = baseline_copper;
    bool identification_accepted = false;
    std::array<float, 4> sample_torque{};
    std::array<float, 4> sample_speed{};
    float measured_power_w = 0.0f;

private:
    void sample_motors();
    void update_control();
    void update_identification();
    void stop_drives();
    void transfer();
    void receive_command(unsigned bus, const hil_hal::Frame &frame);

    std::array<Class_DJIMotor, 4> dji{};
    Class_DJIMotor_Group group;
    std::array<Class_DMMotor, 2> dm{};
    std::array<QD4310_t, 2> qd{};
    std::array<Class_PID, 4> wheel_pid{};
    SpinMode spin;
    PowerControl power;
    std::array<float, 8> shaft_speed{}, shaft_position{};
    std::array<bool, 4> servo_enabled{};
    bool running = false;
};

#endif

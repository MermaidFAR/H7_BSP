#include "virtual_robot_rig.h"
#include "sys_timestamp.h"
#include "sys_fault.h"
#include <cstring>

extern Struct_Sys_Crash_Record Fault_Record;

#include <boost/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
namespace json = boost::json;

struct Report
{
    json::array checks, findings;
    json::object metrics;
    int failures = 0;

    void check(bool passed, const std::string &description)
    {
        checks.emplace_back(json::object{{"description", description}, {"passed", passed}});
        if (!passed)
        {
            ++failures;
            std::cerr << "断言未通过：" << description << '\n';
        }
    }

    template<typename T>
    void metric(const std::string &key, T value)
    {
        if (!std::isfinite(value))
            throw std::runtime_error("测量值不是有限数：" + key);
        metrics[key] = value;
    }
};

void step_ms(VirtualRobotRig &rig, int milliseconds)
{
    for (int i = 0; i < milliseconds; ++i)
        rig.step();
}

Struct_Sys_Health snapshot()
{
    Struct_Sys_Health state{};
    if (!Sys_Health_GetSnapshot(&state))
        throw std::runtime_error("健康服务未能返回一致的快照。");
    return state;
}

const Struct_Sys_Health_Device &find_device(const Struct_Sys_Health &s, const void *bus, unsigned id)
{
    for (unsigned i = 0; i < s.Device_Count; ++i)
        if (s.Device[i].Bus == bus && s.Device[i].Id == id)
            return s.Device[i];
    throw std::runtime_error("在当前健康快照中未找到指定设备。");
}

void test_cruise(VirtualRobotRig &rig, Report &r)
{
    auto state = snapshot();
    r.metric("online_before_feedback", state.Online_Device_Count);
    r.check(!state.Safe_To_Run && !Sys_Health_Is_Safe() && state.Overall_State == HEALTH_STARTING &&
            state.Device_Count == 8 && state.Online_Device_Count == 0 && state.Offline_Device_Count == 0,
            "等待首帧时已登记八台电机，在线数和离线数均为零，运动许可关闭。");
    int bus_counts[3] = {};
    bool probes = true;
    for (unsigned i = 0; i < state.Device_Count; ++i)
    {
        const auto &m = state.Device[i];
        if (!m.Name)
        {
            probes = false;
            continue;
        }
        if (m.Bus == &hfdcan1 && std::string(m.Name) == "DJI") ++bus_counts[0];
        else if (m.Bus == &hfdcan2 && std::string(m.Name) == "DM") ++bus_counts[1];
        else if (m.Bus == &hfdcan3 && std::string(m.Name) == "QD4310") ++bus_counts[2];
        probes = probes && m.Type == HEALTH_DEVICE_MOTOR && !m.Optional &&
                 m.Health.State == HEALTH_STARTING && (m.Health.Reason & HEALTH_REASON_NO_DATA);
    }
    r.check(probes && bus_counts[0] == 4 && bus_counts[1] == 2 && bus_counts[2] == 2,
            "三路总线分别登记了四台 DJI、两台达妙和两台 QDrive，每台都在等待自己的首帧。");
    rig.feedback_enabled[4] = false;
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    state = snapshot();
    r.metric("online_before_last_motor", state.Online_Device_Count);
    r.check(state.Online_Device_Count == 7 && state.Offline_Device_Count == 0 &&
            find_device(state, &hfdcan2, 0x11).Health.State == HEALTH_STARTING && !Sys_Health_Is_Safe(),
            "七台电机收到首帧时，最后一台仍在启动等待，整车继续禁止运动。");
    rig.feedback_enabled[4] = true;
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    state = snapshot();
    r.check(state.Safe_To_Run && Sys_Health_Is_Safe() && state.Overall_State == HEALTH_OK &&
            state.Online_Device_Count == 8, "八台电机反馈齐备后，健康巡检放行整车。");
    const std::array<RigCommand, 3> commands{{
        {SpinMode_GIMBAL_FOLLOW, 1.1f, 0.2f, 0.45f, 0.35f, 80.0f},
        {SpinMode_GIMBAL_LOCK, 0.2f, -0.05f, 4.0f, -0.27f, 80.0f},
        {SpinMode_CHASSIS_FOLLOW, -0.8f, 0.14f, -1.1f, 0.21f, 80.0f}
    }};
    const auto start = hil_hal::now_us();
    const unsigned start_checks = state.Update_Count;
    bool healthy = true, wire_directions = true, wheel_directions = true;
    double max_xy_error = 0, max_forward_error = 0, max_yaw_error = 0, max_wheel_error = 0;
    unsigned direction_samples = 0;
    double dm_error = 0.0, qdrive_error = 0.0;
    for (int tick = 0; tick < 2000; ++tick)
    {
        const int phase = tick < 600 ? 0 : tick < 1300 ? 1 : 2;
        const auto &c = commands[phase];
        rig.command = c;
        rig.step();
        state = snapshot();
        healthy = healthy && state.Online_Device_Count == 8 && state.Overall_State == HEALTH_OK && Sys_Health_Is_Safe();
        const double x = std::cos(double(c.theta)) * c.vx - std::sin(double(c.theta)) * c.vy;
        const double y = std::sin(double(c.theta)) * c.vx + std::cos(double(c.theta)) * c.vy;
        max_xy_error = std::max({max_xy_error, std::abs(x-rig.spin_output.x), std::abs(y-rig.spin_output.y)});
        max_yaw_error = std::max(max_yaw_error, std::abs(double(rig.spin_output.w) - c.vw));
        max_forward_error = std::max(max_forward_error, std::abs(double(rig.spin_output.forward) - (phase == 0 ? 0.0 : -c.vw)));
        const double w = 0.30 * c.vw;
        const double target[4] = {(x-y-w)/0.075, (x+y+w)/0.075, (x+y-w)/0.075, (x-y+w)/0.075};
        for (unsigned i = 0; i < 4; ++i)
        {
            max_wheel_error = std::max(max_wheel_error, std::abs(target[i] - rig.wheel_target[i]));
            wire_directions = wire_directions && rig.wire_updated_us[i] == hil_hal::now_us() &&
                std::abs(rig.wire_target[i] - rig.power_output.torque_nm[i]) <= 1.01 / rig.raw_per_nm;
        }
        for (unsigned node = 0; node < 2; ++node)
        {
            const double dm_expected = std::clamp(double(rig.wheel_target[node]), -30.0, 30.0);
            const double qdrive_expected = std::clamp(double(rig.wheel_target[node+2]) * 60.0 / (2.0 * PI), -1000.0, 1000.0);
            dm_error = std::max(dm_error, std::abs(dm_expected-rig.wire_target[4+node]));
            qdrive_error = std::max(qdrive_error, std::abs(qdrive_expected-rig.wire_target[6+node]));
            wire_directions = wire_directions && rig.wire_updated_us[4+node] == hil_hal::now_us() &&
                              rig.wire_updated_us[6+node] == hil_hal::now_us();
        }
        if (tick == 599 || tick == 1299 || tick == 1999)
        {
            for (unsigned i = 0; i < 8; ++i)
            {
                const double reference = i < 4 ? target[i] : rig.wire_target[i];
                if (std::abs(reference) > 0.01)
                {
                    ++direction_samples;
                    wheel_directions = wheel_directions && rig.driver_feedback_speed[i] * reference > 0.0;
                }
            }
        }
    }
    r.metric("control_steps", 2000);
    r.metric("elapsed_ms", (hil_hal::now_us()-start)/1000.0);
    r.metric("health_inspections", state.Update_Count-start_checks);
    r.metric("online_at_end", state.Online_Device_Count);
    r.metric("max_translation_error_m_s", max_xy_error);
    r.metric("max_yaw_error_rad_s", max_yaw_error);
    r.metric("max_forward_error_rad_s", max_forward_error);
    r.metric("max_wheel_target_error_rad_s", max_wheel_error);
    r.metric("max_dm_target_error_rad_s", dm_error);
    r.metric("max_qdrive_target_error_rpm", qdrive_error);
    r.check(dm_error < 1.0e-6 && qdrive_error < 1000.0 / 32767.0 + 1.0e-5,
            "四台辅助电机的线上指令符合各自轮速和协议单位，误差在一个量化单位之内。");
    r.metric("nonzero_direction_samples", direction_samples);
    r.check(healthy && hil_hal::now_us()-start == 2000000 && state.Update_Count-start_checks == 40,
            "两秒巡航包括两千个控制步和四十次巡检，全程八台在线且允许运行。");
    r.check(max_forward_error == 0 && max_yaw_error == 0 && max_xy_error < 0.00005 && max_wheel_error < 0.001,
            "三种模式的横纵速度和四轮分配符合独立运动学计算，偏航直通和模式前馈完全相符。");
    r.check(wire_directions && wheel_directions && direction_samples == 24,
            "各控制步的 DJI 总线力矩符合限幅输出，三个稳态末端的非零目标均得到同向速度反馈。");
}

void test_disconnect(VirtualRobotRig &rig, Report &r)
{
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    step_ms(rig, 500);
    r.check(Sys_Health_Is_Safe() && snapshot().Online_Device_Count == 8, "断线前整车已稳定运行半秒。");
    rig.feedback_enabled[4] = false;
    const auto last_frame = hil_hal::now_us();
    const unsigned timeout = DM_MOTOR_DEFAULT_FEEDBACK_TIMEOUT_MS;
    const unsigned deadline = timeout + SYS_HEALTH_PERIOD_MS;
    unsigned delay = 0;
    while (delay < deadline + SYS_HEALTH_PERIOD_MS && Sys_Health_Is_Safe())
    {
        rig.step();
        ++delay;
    }
    auto state = snapshot();
    const auto &lost = find_device(state, &hfdcan2, 0x11);
    r.metric("feedback_timeout_ms", timeout);
    r.metric("last_feedback_ms", last_frame / 1000.0);
    r.metric("trip_delay_ms", delay);
    r.metric("offline_sample_age_ms", lost.Health.Data_Age_ms);
    r.metric("trip_at_ms", hil_hal::now_us()/1000.0);
    r.check(!Sys_Health_Is_Safe() && delay > timeout && delay <= deadline &&
            state.Online_Device_Count == 7 && state.Offline_Device_Count == 1 &&
            lost.Health.Data_Age_ms == delay && lost.Health.State == HEALTH_OFFLINE && (lost.Health.Reason & HEALTH_REASON_STALE),
            "断线仅影响目标达妙电机，超时后一个巡检周期内撤销运动许可。");
    unsigned safe_outputs = 0;
    for (unsigned i = 0; i < 8; ++i)
        safe_outputs += rig.wire_target[i] == 0.0f && rig.wire_updated_us[i] == hil_hal::now_us();
    r.metric("motors_stopped_on_trip_tick", safe_outputs);
    r.check(safe_outputs == 8, "熔断发生的同一个控制周期，八台电机在线上都收到零力矩或失能命令。");

    // 仅放过下一毫秒的一帧，然后在两次巡检之间持续屏蔽该电机。
    const uint64_t before_rx = hil_hal::stats(2).rx;
    rig.feedback_enabled[4] = true;
    rig.step();
    const auto pulse = hil_hal::now_us();
    rig.feedback_enabled[4] = false;
    step_ms(rig, SYS_HEALTH_PERIOD_MS-1);
    state = snapshot();
    const bool first_held = !Sys_Health_Is_Safe() &&
        (find_device(state, &hfdcan2, 0x11).Health.Reason & HEALTH_REASON_RECOVERING);
    r.check(first_held, "孤立反馈帧经过第一次恢复巡检后，联锁仍保持关闭。");
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    state = snapshot();
    const auto &after_pulse = find_device(state, &hfdcan2, 0x11);
    const bool pulse_rearmed = Sys_Health_Is_Safe();
    const auto decision = hil_hal::now_us();
    // 同总线另一台电机每毫秒发送一帧，减去它的帧数得到故障节点的实际接收量。
    const auto pulse_frames = hil_hal::stats(2).rx - before_rx - 2*SYS_HEALTH_PERIOD_MS;
    r.metric("isolated_feedback_frames", pulse_frames);
    r.metric("isolated_feedback_at_ms", pulse/1000.0);
    r.metric("single_frame_rearm", pulse_rearmed);
    unsigned rearmed_motors = 0;
    for (unsigned i = 0; i < 8; ++i)
        rearmed_motors += rig.wire_updated_us[i] == decision && rig.wire_target[i] != 0.0f;
    r.metric("motors_with_nonzero_command_after_single_frame", rearmed_motors);
    r.metric("single_frame_age_at_second_check_ms", after_pulse.Health.Data_Age_ms);
    r.metric("second_check_at_ms", decision/1000.0);
    r.check(pulse_frames == 1, "两次巡检的整个观察窗内，故障电机实际只返回一帧。");
    r.check(!pulse_rearmed, "单帧抖动且随后持续断流时，第二次巡检仍应保持联锁。");
    unsigned open_ticks = 0;
    for (unsigned i = 0; i < SYS_HEALTH_PERIOD_MS; ++i)
    {
        open_ticks += Sys_Health_Is_Safe();
        rig.step();
    }
    r.metric("single_frame_open_window_ms", open_ticks);
    r.metric("post_pulse_check_at_ms", hil_hal::now_us()/1000.0);
    r.check(!Sys_Health_Is_Safe() && snapshot().Offline_Device_Count == 1, "孤立帧过期后，健康服务报告该节点离线。");
    if (pulse_frames == 1 && first_held && pulse_rearmed)
    {
        r.findings.emplace_back(json::object{
            {"id", "DM_SINGLE_FRAME_REARM"}, {"scenario", "single_motor_disconnect_and_recovery"},
            {"description", "同一帧达妙反馈在两次健康巡检中均未超过一百毫秒，恢复计数两次递增，持续断流时仍重新放行运动。"},
            {"call_chain", json::array{
                "User_File/BSP/CAN/bsp_can.c:290 HAL_FDCAN_RxFifo0Callback",
                "User_File/Device/Peripheral/Motor/DMmotor/dm_motor.cpp:135 Class_DMMotor::FeedbackCallback",
                "User_File/Device/Peripheral/Motor/DMmotor/dm_motor.cpp:229 Class_DMMotor::Health_Probe",
                "User_File/System/Health/sys_health.cpp:339 Health_Update_Motors",
                "User_File/System/Health/sys_health.cpp:290 Health_Add_Motor",
                "User_File/System/Health/sys_health.cpp:110 Health_Data_State",
                "User_File/System/Health/sys_health.cpp:307 Health_Add_Motor",
                "User_File/System/Health/sys_health.cpp:79 Health_Set_State",
                "User_File/System/Health/sys_health.cpp:434 Sys_Health_Update",
                "User_File/System/Health/sys_health.cpp:461 Sys_Health_Is_Safe"}}});
    }
    const auto resume = hil_hal::now_us();
    rig.feedback_enabled[4] = true;
    unsigned recovery_checks = 0;
    bool early = false;
    for (unsigned i = 0; i < 3*SYS_HEALTH_PERIOD_MS && !Sys_Health_Is_Safe(); ++i)
    {
        const auto count = snapshot().Update_Count;
        rig.step();
        state = snapshot();
        if (state.Update_Count != count)
        {
            ++recovery_checks;
            if (recovery_checks < SYS_HEALTH_RECOVERY_CHECKS)
                early = early || state.Overall_State == HEALTH_OK || Sys_Health_Is_Safe();
        }
    }
    r.metric("continuous_recovery_checks", recovery_checks);
    r.metric("continuous_recovery_delay_ms", (hil_hal::now_us()-resume)/1000.0);
    r.check(!early && recovery_checks == SYS_HEALTH_RECOVERY_CHECKS && Sys_Health_Is_Safe() &&
            snapshot().Overall_State == HEALTH_OK, "持续恢复反馈后，恰好两次健康巡检才重新放行整车。");
}

void test_brownout(VirtualRobotRig &rig, Report &r)
{
    step_ms(rig, 200);
    r.check(Sys_Health_Is_Safe() && snapshot().Power_Voltage_V == 24.0f, "注入欠压前电源为二十四伏，整车在线。");
    hil_hal::set_voltage(17.2f);
    unsigned trip = 0;
    while (trip < SYS_HEALTH_PERIOD_MS && Sys_Health_Is_Safe())
    {
        rig.step();
        ++trip;
    }
    auto state = snapshot();
    r.metric("brownout_trip_ms", trip);
    r.metric("brownout_voltage_v", state.Power_Voltage_V);
    r.metric("brownout_reason_bits", state.Power.Reason);
    r.metric("online_during_brownout", state.Online_Device_Count);
    r.check(!Sys_Health_Is_Safe() && state.Power.State == HEALTH_FAULT &&
            state.Power.Reason == HEALTH_REASON_UNDERVOLTAGE && std::abs(state.Power_Voltage_V-17.2f) < 0.001f,
            "供电降至十七点二伏后，电源项准确报告欠压，运动许可关闭。");
    bool motor_ok = state.Device_Count == 8 && state.Online_Device_Count == 8;
    for (unsigned i = 0; i < state.Device_Count; ++i)
        motor_ok = motor_ok && state.Device[i].Health.State == HEALTH_OK && state.Device[i].Health.Reason == 0;
    r.check(motor_ok && state.IMU.State == HEALTH_OK, "欠压期间八条电机反馈链和惯性传感器均保持正常。");
    hil_hal::set_voltage(24.0f);
    const auto count = state.Update_Count;
    const auto restore = hil_hal::now_us();
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    state = snapshot();
    r.check(!Sys_Health_Is_Safe() && (state.Power.Reason & HEALTH_REASON_RECOVERING),
            "电压回升后的第一次巡检保留故障并标注正在恢复。");
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    state = snapshot();
    r.metric("voltage_recovery_checks", state.Update_Count-count);
    r.metric("voltage_recovery_delay_ms", (hil_hal::now_us()-restore)/1000.0);
    r.check(Sys_Health_Is_Safe() && state.Power.State == HEALTH_OK && state.Power.Reason == 0,
            "第二次巡检确认电源恢复后，整车重新放行。");

    hil_hal::set_voltage(17.2f);
    hil_hal::set_imu_connected(false);
    step_ms(rig, SYS_HEALTH_IMU_TIMEOUT_MS + SYS_HEALTH_PERIOD_MS);
    state = snapshot();
    r.check(state.Power.Reason == HEALTH_REASON_UNDERVOLTAGE && (state.IMU.Reason & HEALTH_REASON_STALE) &&
            state.IMU.State == HEALTH_OFFLINE && state.Online_Device_Count == 8 && !Sys_Health_Is_Safe(),
            "叠加惯性传感器失联后，两个故障分别出现在对应设备项，电机在线数仍为八。");
    hil_hal::set_voltage(24.0f);
    step_ms(rig, SYS_HEALTH_RECOVERY_CHECKS*SYS_HEALTH_PERIOD_MS);
    state = snapshot();
    r.check(state.Power.State == HEALTH_OK && state.IMU.State == HEALTH_OFFLINE && !Sys_Health_Is_Safe(),
            "只恢复电压时，尚未恢复的惯性传感器继续阻止运动。");
    hil_hal::set_imu_connected(true);
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    r.check(!Sys_Health_Is_Safe(), "惯性传感器的第一次恢复巡检仍保持联锁。");
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    r.check(Sys_Health_Is_Safe(), "惯性传感器的第二次恢复巡检放行整车。");
    hil_hal::set_adc_valid(false);
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    state = snapshot();
    r.check((state.Power.Reason & HEALTH_REASON_ADC) && !(state.Power.Reason & HEALTH_REASON_UNDERVOLTAGE) &&
            !Sys_Health_Is_Safe() && state.Online_Device_Count == 8, "运行中断开 ADC 会单独报告采样故障。");
    hil_hal::set_adc_valid(true);
    step_ms(rig, SYS_HEALTH_RECOVERY_CHECKS*SYS_HEALTH_PERIOD_MS);
    r.check(Sys_Health_Is_Safe() && snapshot().Overall_State == HEALTH_OK, "ADC 恢复后，整车回到正常状态。");
}

struct DiagnosticFrame
{
    unsigned sequence;
    uint64_t delivered_us;
};

std::array<std::vector<DiagnosticFrame>, 3> diagnostics;

void count_feedback(FDCAN_HandleTypeDef *, uint32_t, uint8_t *, uint32_t length, void *context)
{
    if (length == 8)
        ++*static_cast<unsigned *>(context);
}

void observe_tx(unsigned bus, const hil_hal::Frame &frame)
{
    if (frame.id < 0x710 || frame.id > 0x712)
        return;
    if (frame.id != 0x70f+bus || frame.len != 2 || frame.data[1] != bus)
        throw std::runtime_error("总线测试帧的路由或载荷损坏。");
    diagnostics.at(bus-1).push_back({frame.data[0], hil_hal::now_us()});
}

void test_backpressure(VirtualRobotRig &rig, Report &r)
{
    step_ms(rig, 200);
    FDCAN_HandleTypeDef *handles[3] = {&hfdcan1, &hfdcan2, &hfdcan3};
    std::array<hil_hal::BusStats, 3> before;
    std::array<unsigned, 3> accepted{};
    std::array<bool, 50> accepted_bus1{};
    for (unsigned bus = 1; bus <= 3; ++bus)
        before[bus-1] = hil_hal::stats(bus);
    // 这些计数器与生产驱动监听同一反馈标识符，在真实的中断分发路径上计数。
    static std::array<unsigned, 4> feedback_counts{};
    constexpr unsigned feedback_ids[] = {0x11, 0x12, 0x501, 0x502};
    for (unsigned i = 0; i < feedback_counts.size(); ++i)
        if (!BSP_CAN_RegisterCallback(feedback_ids[i], handles[1+i/2], count_feedback, &feedback_counts[i]))
            throw std::runtime_error("未能登记反馈帧计数器。");
    hil_hal::set_tx_observer(observe_tx);
    hil_hal::set_tx_blocked(1, true);
    const auto start = hil_hal::now_us();
    bool on_time = true;
    for (unsigned tick = 1; tick <= 50; ++tick)
    {
        for (unsigned i = 0; i < 3; ++i)
        {
            Struct_CAN_Tx_Msg msg{};
            msg.hfdcan = handles[i];
            msg.id = 0x710+i;
            msg.len = 2;
            msg.data[0] = tick;
            msg.data[1] = i+1;
            const bool queued = CAN_Tx_Submit(&msg);
            accepted[i] += queued;
            if (i == 0) accepted_bus1[tick-1] = queued;
        }
        rig.step();
        for (unsigned bus = 2; bus <= 3; ++bus)
        {
            const auto &delivered = diagnostics[bus-1];
            on_time = on_time && delivered.size() == tick && delivered.back().sequence == tick &&
                      delivered.back().delivered_us == start + tick*1000;
        }
        for (unsigned i = 4; i < 8; ++i)
            on_time = on_time && rig.wire_updated_us[i] == hil_hal::now_us() && feedback_counts[i-4] == tick;
    }
    for (unsigned i = 0; i < feedback_counts.size(); ++i)
        r.metric(std::string(i < 2 ? "dm_node_" : "qd4310_node_") + std::to_string(1+i%2) + "_rx_callbacks", feedback_counts[i]);
    r.metric("backpressure_duration_ms", (hil_hal::now_us()-start)/1000.0);
    for (unsigned bus = 1; bus <= 3; ++bus)
    {
        const auto after = hil_hal::stats(bus);
        const auto &b = before[bus-1];
        const std::string key = "fdcan"+std::to_string(bus)+"_";
        const auto management = diagnostics[bus-1].size();
        r.metric(key+"tx_frames", after.tx-b.tx);
        r.metric(key+"motor_tx_frames", after.tx-b.tx-management);
        r.metric(key+"rx_frames", after.rx-b.rx);
        r.metric(key+"rx_dropped", after.rx_dropped-b.rx_dropped);
        r.metric(key+"blocked_attempts", after.blocked-b.blocked);
        r.metric(key+"diagnostics_queued", accepted[bus-1]);
        r.metric(key+"diagnostics_rejected", 50-accepted[bus-1]);
        r.metric(key+"diagnostics_delivered", management);
        if (bus == 1)
            r.check(after.tx == b.tx && after.blocked > b.blocked && accepted[0] > 0 && accepted[0] < 50 &&
                    after.rx-b.rx == 200 && after.rx_dropped == b.rx_dropped, "第一路发送邮箱保持满载，软件队列拒绝超额提交，其接收端仍收到两百帧。");
        else
            r.check(accepted[bus-1] == 50 && management == 50 && after.tx-b.tx == 150 &&
                    after.rx-b.rx == 100 && after.rx_dropped == b.rx_dropped && after.blocked == b.blocked,
                    "第" + std::to_string(bus) + "路完成全部一百帧电机发送、五十帧有序发送和一百帧接收。");
    }
    r.check(on_time && Sys_Health_Is_Safe(), "未拥塞总线的有序报文逐帧同周期送达，两路的四台电机每毫秒都收到自己的命令。");
    hil_hal::set_tx_blocked(1, false);
    unsigned first_motion_ms = 0;
    bool first_motion_seen = false;
    for (unsigned tick = 1; tick <= 25; ++tick)
    {
        rig.step();
        if (!first_motion_seen && rig.wire_updated_us[0] == hil_hal::now_us())
        {
            first_motion_seen = true;
            first_motion_ms = tick;
        }
    }
    unsigned previous = 0;
    bool ordered_and_fresh = true;
    for (const auto &frame : diagnostics[0])
    {
        const auto submitted = start + (frame.sequence-1)*1000;
        ordered_and_fresh = ordered_and_fresh && frame.sequence > previous && frame.sequence <= 50 &&
                            accepted_bus1.at(frame.sequence-1) &&
                            frame.delivered_us-submitted <= CAN_TX_SLOT_MAX_AGE_US;
        previous = frame.sequence;
    }
    r.metric("fdcan1_queue_delivered_after_unlock", diagnostics[0].size());
    r.metric("fdcan1_queue_expired", accepted[0]-diagnostics[0].size());
    r.metric("fdcan1_first_motion_after_unlock_ms", first_motion_ms);
    r.check(first_motion_seen && ordered_and_fresh && !diagnostics[0].empty() &&
            diagnostics[0].size() < accepted[0] && rig.wire_updated_us[0] == hil_hal::now_us(),
            "解锁后第一路恢复发送，队列中仍新鲜的报文按序到达，过期报文没有补发。");
    hil_hal::set_tx_observer(nullptr);
}

void test_profile_and_fault(VirtualRobotRig &rig, Report &r)
{
    step_ms(rig, 250);
    Sys_Profile_Init();
    Sys_Profile_Reset_All();
    const Enum_Sys_Profile_Slot slot = SYS_PROFILE_SLOT_BMI088_VQF;
    const uint32_t now = Sys_Profile_Begin();
    Sys_Profile_End(slot, now - 504U, 500U);
    Sys_Profile_Init();
    Sys_Profile_End(slot, now - 496U, 496U);
    Struct_Sys_Profile_Stat stat{};
    r.check(Sys_Profile_Get_Stat(slot, &stat) && stat.Last_us == 496 && stat.Avg_us == 503 &&
            stat.Max_us == 504 && stat.Budget_us == 496 && stat.Sample_Count == 2 &&
            stat.Overrun_Count == 1, "重复初始化保留样本，恰好达到预算不计超时。");
    r.check(!Sys_Profile_Get_Stat(SYS_PROFILE_MAX_SLOTS, &stat) &&
            !Sys_Profile_Get_Stat(slot, nullptr), "拒绝无效槽和空输出。");

    std::memset(&Fault_Record, 0xA5, sizeof(Fault_Record));
    Sys_Fault_Init();
    r.check(!Sys_Fault_Has_Pending_Record() && Fault_Record.Magic == 0 &&
            Sys_Fault_Get_Boot_Crash_Count() == 0, "冷启动丢弃随机内容。");
    r.check(Sys_Fault_Compute_CRC32("123456789", 9) == 0xCBF43926U &&
            Sys_Fault_Compute_CRC32(nullptr, 0) == 0U, "IEEE CRC32 标准校验值匹配。");
    Sys_Fault_Append_Line("line %u", 1U);
    Sys_Fault_Append_Line("%03000d", 42);
    Sys_Fault_Append_Line("ignored");
    r.check(Fault_Record.Text_Length == sizeof(Fault_Record.Text) - 1 &&
            !std::strncmp(Fault_Record.Text, "line 1\n", 7) &&
            Fault_Record.Text[2558] == '0' && Fault_Record.Text[2559] == 0 &&
            Fault_Record.Reserved == 0 && Fault_Record.Crc32 == 0, "追加超长行后保留结束符和相邻字段。");

    Struct_Sys_Crash_Record record{};
    Sys_Fault_Handle_Exception(0xFFFFFFFD, 0x20001000, 1);
    Sys_Fault_Init();
    r.check(Sys_Fault_Has_Pending_Record() && !Sys_Fault_Read_Pending(nullptr) &&
            Sys_Fault_Read_Pending(&record) && record.Magic == SYS_FAULT_MAGIC &&
            record.Version == 1 && record.Sequence == 1 && record.Fault_Type == 1 &&
            record.Fault_LR == 0xFFFFFFFD && record.Fault_SP == 0x20001000 &&
            record.Timestamp_us == hil_hal::now_us() && std::strstr(record.Text, "arm-none-eabi-addr2line") &&
            record.Crc32 == Sys_Fault_Compute_CRC32(&record, offsetof(Struct_Sys_Crash_Record, Crc32)),
            "模拟复位后可读取完整异常记录。");
    Sys_Health_Update();
    const Struct_Sys_Health published = snapshot();
    r.check(published.ABI_Version == 6 && published.ABI_Size == sizeof(published) &&
            published.Sequence == published.Sequence_End && !(published.Sequence & 1U) &&
            !std::memcmp(&published.Profile[slot], &stat, sizeof(stat)) &&
            published.Crash_Record_Pending == 1 && published.Crash_Boot_Count == 1 &&
            Sys_Health_Is_Safe(), "ABI v6 一致发布统计与崩溃状态，保持安全许可。");

    Sys_Fault_Handle_Exception(0xFFFFFFF1, 0x2001FF80, 3);
    Sys_Fault_Init();
    r.check(Sys_Fault_Read_Pending(&record) && record.Sequence == 2 && record.Fault_Type == 3,
            "连续异常递增序号并保留最新记录。");
    Sys_Fault_Clear_Pending();
    Sys_Fault_Init();
    Sys_Profile_Reset(slot);
    Sys_Health_Update();
    const Struct_Sys_Health cleared = snapshot();
    r.check(!Sys_Fault_Read_Pending(&record) && !cleared.Crash_Record_Pending &&
            cleared.Crash_Boot_Count == 2 && !cleared.Profile[slot].Sample_Count &&
            !cleared.Profile[slot].Max_us, "归档清除跨复位生效，保留累计序号，统计槽可单独复位。");
    Sys_Fault_Handle_Exception(0xFFFFFFFD, 0x20001000, 4);
    Sys_Fault_Init();
    r.check(Sys_Fault_Read_Pending(&record) && record.Sequence == 3, "归档后序号继续递增。");
    Fault_Record.Text[0] ^= 1;
    r.check(!Sys_Fault_Read_Pending(&record), "读取时拒绝已损坏的记录。");
    Sys_Fault_Init();
    r.check(!Sys_Fault_Has_Pending_Record() && !Fault_Record.Magic, "启动时清除 CRC 损坏的记录。");

    hil_hal::advance_us(0xFFFFFF00U - Sys_Profile_Begin());
    const uint32_t start = Sys_Profile_Begin();
    hil_hal::advance_us(768);
    Sys_Profile_End(slot, start, 500U);
    r.check(start == 0xFFFFFF00U && Sys_Profile_Begin() == 0x200U &&
            Sys_Profile_Get_Stat(slot, &stat) && stat.Last_us == 768 && stat.Avg_us == 768 &&
            stat.Sample_Count == 1 && stat.Overrun_Count == 1, "32 位计数器跨零后得到 768 微秒。");
    Sys_Profile_Reset_All();
    r.check(Sys_Profile_Get_Stat(slot, &stat) && !stat.Sample_Count && !stat.Overrun_Count &&
            !stat.Avg_us && !stat.Last_us && !stat.Budget_us, "全局复位清空统计。");
}

void test_seqlock(VirtualRobotRig &rig, Report &r)
{
    step_ms(rig, 250);
    auto state = snapshot();
    r.metric("abi_version", state.ABI_Version);
    r.metric("abi_size_host_bytes", state.ABI_Size);
    r.metric("published_sequence", state.Sequence);
    r.check(Sys_Health_Is_Safe() && state.ABI_Version == 6 && state.ABI_Version == SYS_HEALTH_ABI_VERSION &&
            state.ABI_Size == sizeof(Struct_Sys_Health) && state.Sequence == state.Sequence_End &&
            (state.Sequence & 1U) == 0, "健康快照的版本、主机结构体大小和首尾偶数序号一致。");

    // 校验非电机通用设备接入：Optional=true 辅助设备离线只降级到 WARN 且不锁死整车；
    // Optional=false 安全关键设备离线则立即撤销运动许可。
    struct AuxDevice { const char *name; Enum_Sys_Health_Device_Type type; uint32_t id; uint64_t last_us; bool rx; bool fault; bool optional; };
    auto probe = [](void *ctx, Struct_Sys_Health_Device_Sample *out) -> bool {
        const auto *d = static_cast<const AuxDevice *>(ctx);
        out->Name = d->name;
        out->Type = d->type;
        out->Id = d->id;
        out->Last_Feedback_us = d->last_us;
        out->Feedback_Timeout_us = 100000ULL;
        out->Feedback_Received = d->rx;
        out->Enabled = d->rx;
        out->Device_Fault = d->fault;
        out->Optional = d->optional;
        return true;
    };
    AuxDevice vision{"Vision", HEALTH_DEVICE_COMM, 1U, hil_hal::now_us(), true, false, true};
    AuxDevice rc{"RC", HEALTH_DEVICE_REMOTE, 2U, hil_hal::now_us(), true, false, false};
    r.check(Sys_Health_Register_Device(probe, &vision) && Sys_Health_Register_Device(probe, &rc),
            "通用健康接口可同时登记辅助视觉设备和关键遥控器。");
    for (int k = 0; k < 3; ++k)
    {
        rc.last_us = hil_hal::now_us();
        step_ms(rig, SYS_HEALTH_PERIOD_MS);
    }
    auto aux_state = snapshot();
    const auto &vision_item = find_device(aux_state, nullptr, 1U);
    r.check(vision_item.Health.State == HEALTH_OFFLINE && aux_state.Overall_State == HEALTH_WARN &&
            Sys_Health_Is_Safe(), "辅助设备离线后单设备报离线、整车报警告，但保持安全运动许可。");
    step_ms(rig, 150);
    r.check(!Sys_Health_Is_Safe() && find_device(snapshot(), nullptr, 2U).Health.State == HEALTH_OFFLINE,
            "安全关键的通用遥控器离线后撤销运动许可。");
    r.check(Sys_Health_Unregister_Device(probe, &vision) && Sys_Health_Unregister_Device(probe, &rc),
            "注销通用设备后系统可恢复到原状态。");
    step_ms(rig, SYS_HEALTH_PERIOD_MS);
    state = snapshot();
    r.check(Sys_Health_Is_Safe() && state.Overall_State == HEALTH_OK, "注销离线通用设备后整车重新放行。");
    const auto previous_count = state.Update_Count;
    rig.health_updates = false;
    step_ms(rig, SYS_HEALTH_STALE_TIMEOUT_US/1000);
    r.metric("fresh_at_us", hil_hal::now_us()-state.Updated_At_us);
    r.check(Sys_Health_Is_Safe() && snapshot().Update_Count == previous_count, "巡检停止后，快照年龄恰好三百毫秒时仍有效。");
    hil_hal::advance_us(1);
    r.metric("first_rejected_at_us", hil_hal::now_us()-state.Updated_At_us);
    r.check(!Sys_Health_Is_Safe() && SYS_Health.Safe_To_Run == 1 && snapshot().Sequence == state.Sequence,
            "快照再老一微秒时，生产许可接口拒绝已过期的运动许可。");
    step_ms(rig, 1);
    r.check(std::all_of(rig.wire_target.begin(), rig.wire_target.end(), [](float x){ return x == 0.0f; }),
            "控制环在下一个控制步将所有过期运动目标切换为安全输出。");
    const auto saved = SYS_Health.Sequence;
    SYS_Health.Sequence = SYS_Health.Sequence_End = saved+1;
    r.check(!Sys_Health_GetSnapshot(&state), "首尾序号同为奇数时，生产快照接口拒绝写入中的数据。");
    SYS_Health.Sequence = saved;
    SYS_Health.Sequence_End = saved+2;
    r.check(!Sys_Health_GetSnapshot(&state), "首尾序号虽为偶数但不相等时，生产快照接口拒绝混合版本。");
    SYS_Health.Sequence_End = saved;
    r.check(Sys_Health_GetSnapshot(&state), "恢复同一偶数序号后，生产快照接口重新接受一致副本。");
    // 按调试器读内存的顺序，在复制结束和复读首序号之间插入一次真正的发布。
    const auto begin = SYS_Health.Sequence;
    const auto copy = snapshot();
    Sys_Health_Update();
    const auto final_sequence = SYS_Health.Sequence;
    r.metric("sequence_after_interleaved_publish", final_sequence);
    r.check(begin == copy.Sequence_End && begin != final_sequence && (final_sequence & 1U) == 0,
            "异步读取期间插入一次真实发布，末尾复读首序号能识别其间发生的版本变化。");
}

// 前 1 s 留给初始辨识，后 2 s 覆盖 80 W 到 45 W 的预算阶跃。
constexpr int identification_warmup_ms = 1000;
constexpr double coefficient_tolerance_percent = 1.0;

struct CoefficientTrace
{
    CoefficientTrace(double initial, double truth)
        : baseline(initial), reference(truth), estimate(initial), minimum(initial)
    {
    }

    void observe(double updated, int elapsed_ms, bool accepted)
    {
        const double previous_error = std::abs(estimate - reference);
        const double new_error = std::abs(updated - reference);
        // 两个系数共同拟合带纹波的功率，单次误差回升只作诊断。
        // 预热后逐拍检查，包括拒绝本次测量、沿用上次估计的周期。
        if (elapsed_ms > identification_warmup_ms)
            steady_max_error = std::max(steady_max_error, new_error);
        if (accepted && new_error > previous_error)
        {
            ++reversals;
            if (reversals == 1)
            {
                first_reversal_ms = elapsed_ms;
                first_before = estimate;
                first_after = updated;
            }
            largest_increase = std::max(largest_increase, new_error - previous_error);
        }
        minimum = std::min(minimum, updated);
        estimate = updated;
    }

    void report(Report &r, const std::string &key, const std::string &label) const
    {
        const double error = std::abs(estimate - reference);
        const double tolerance = reference * (coefficient_tolerance_percent / 100.0);
        r.metric(key + "_baseline", baseline);
        r.metric(key + "_true", reference);
        r.metric(key + "_final", estimate);
        r.metric(key + "_minimum", minimum);
        r.metric(key + "_absolute_error", error);
        r.metric(key + "_relative_error_percent", 100.0 * error / reference);
        r.metric(key + "_steady_max_relative_error_percent", 100.0 * steady_max_error / reference);
        r.metric(key + "_error_increase_count", reversals);
        r.metric(key + "_max_error_increase", largest_increase);
        if (reversals != 0)
        {
            r.metric(key + "_first_increase_ms", first_reversal_ms);
            r.metric(key + "_first_increase_before", first_before);
            r.metric(key + "_first_increase_after", first_after);
        }
        r.check(minimum >= baseline, label + "在整个辨识过程中均达到初始化下限。");
        r.check(error <= tolerance, label + "在三秒末的相对误差不超过百分之一。");
        r.check(steady_max_error <= tolerance, label + "在预热后的每个控制周期内相对误差均不超过百分之一。");
    }

    double baseline, reference, estimate, minimum;
    double steady_max_error = 0.0;
    int reversals = 0;
    int first_reversal_ms = 0;
    double first_before = 0.0, first_after = 0.0, largest_increase = 0.0;
};

void test_power(VirtualRobotRig &rig, Report &r)
{
    rig.command.mode = SpinMode_GIMBAL_LOCK;
    rig.command.vx = rig.command.vy = rig.command.vw = rig.command.theta = 0.0f;
    rig.command.budget_w = 80.0f;
    for (int tick = 0; tick < 250 && !Sys_Health_Is_Safe(); ++tick)
        rig.step();
    r.check(Sys_Health_Is_Safe(), "辨识开始前，整车健康联锁已放行。");
    rig.identification_enabled = true;

    CoefficientTrace friction(rig.baseline_friction, rig.true_friction);
    CoefficientTrace copper(rig.baseline_copper, rig.true_copper);
    int accepted = 0;
    int steady_accepted[2] = {};
    int safe_steps = 0;
    int limited_steps[2] = {};
    float scale_at_step[2] = {};
    double peak_power[2] = {};
    double max_excess = 0.0, max_power_difference = 0.0, max_torque_difference = 0.0;
    double max_noise = 0.0, max_wire_difference = 0.0;
    int fresh_wheel_commands = 0;
    bool valid = true;
    const uint64_t started_us = SYS_Timestamp_Get_Microsecond();
    for (int index = 0; index < 3000; ++index)
    {
        const double t = index * 0.001;
        const int phase = index < 1500 ? 0 : 1;
        const float limit = phase == 0 ? 80.0f : 45.0f;
        rig.command.budget_w = limit;
        rig.command.vx = static_cast<float>(0.8 + 0.7 * std::sin(12.0 * t));
        rig.command.vy = static_cast<float>(0.3 * std::sin(8.0 * t));
        rig.command.vw = static_cast<float>(5.0 + 4.0 * std::sin(16.0 * t));
        // 预算阶跃前后保持同一组高转速指令，使阶跃两侧的限幅数据可以对照。
        if (index >= 1480 && index < 1550)
        {
            rig.command.vx = 0.8f;
            rig.command.vy = 0.0f;
            rig.command.vw = 14.0f;
        }
        rig.step();
        safe_steps += Sys_Health_Is_Safe() ? 1 : 0;
        accepted += rig.identification_accepted ? 1 : 0;
        const int elapsed_ms = index + 1;
        if (elapsed_ms > identification_warmup_ms && rig.identification_accepted)
            ++steady_accepted[phase];
        friction.observe(rig.friction_estimate, elapsed_ms, rig.identification_accepted);
        copper.observe(rig.copper_estimate, elapsed_ms, rig.identification_accepted);

        // 用四轮实际输出力矩重算功率，以独立验证限幅器同时报告的预测功率。
        const auto &input = rig.power_input;
        const auto &output = rig.power_output;
        double watts = rig.static_power_w;
        double noiseless_measurement = rig.static_power_w;
        for (int wheel = 0; wheel < 4; ++wheel)
        {
            const double torque = output.torque_nm[wheel];
            const double speed = input.speed_rad_s[wheel];
            const double requested = input.desired_torque_nm[wheel];
            const double torque_error = std::abs(torque - requested * output.scale);
            max_torque_difference = std::max(max_torque_difference, torque_error);
            max_wire_difference = std::max(max_wire_difference, std::abs(torque - rig.wire_target[wheel]));
            fresh_wheel_commands += rig.wire_updated_us[wheel] == SYS_Timestamp_Get_Microsecond();
            watts += rig.friction_used * std::abs(speed) + rig.copper_used * torque * torque
                   + std::max(0.0, torque * speed);

            const double measured_speed = rig.sample_speed[wheel];
            const double measured_torque = rig.sample_torque[wheel];
            noiseless_measurement += rig.true_friction * std::abs(measured_speed)
                                   + rig.true_copper * measured_torque * measured_torque
                                   + measured_torque * measured_speed;
            valid = valid && std::isfinite(torque_error);
        }
        if (rig.identification_accepted)
            max_noise = std::max(max_noise, std::abs(noiseless_measurement - rig.measured_power_w));
        valid = valid && std::isfinite(watts) && std::isfinite(output.estimated_power_w)
             && std::isfinite(rig.friction_estimate) && std::isfinite(rig.copper_estimate)
             && std::isfinite(rig.measured_power_w) && std::isfinite(noiseless_measurement)
             && output.scale >= 0.0f && output.scale <= 1.0f && input.power_limit_w == limit;
        max_excess = std::max({max_excess, watts - limit, double(output.estimated_power_w) - limit});
        max_power_difference = std::max(max_power_difference, std::abs(watts - output.estimated_power_w));
        peak_power[phase] = std::max(peak_power[phase], watts);
        limited_steps[phase] += output.limited && output.scale > 0.0f && output.scale < 1.0f;
        if (index == 1499 || index == 1500)
        {
            const std::string edge = phase == 0 ? "before_drop_" : "after_drop_";
            scale_at_step[phase] = output.scale;
            r.metric(edge + "budget_w", input.power_limit_w);
            r.metric(edge + "power_w", watts);
            r.metric(edge + "scale", output.scale);
        }
    }
    const uint64_t elapsed_us = SYS_Timestamp_Get_Microsecond() - started_us;
    r.metric("elapsed_ms", elapsed_us / 1000.0);
    r.metric("control_steps", 3000);
    r.metric("accepted_identification_samples", accepted);
    r.metric("rejected_identification_samples", 3000 - accepted);
    r.metric("max_accepted_power_noise_w", max_noise);
    r.metric("limited_steps_80w", limited_steps[0]);
    r.metric("limited_steps_45w", limited_steps[1]);
    r.metric("peak_recomputed_power_80w", peak_power[0]);
    r.metric("peak_recomputed_power_45w", peak_power[1]);
    r.metric("max_budget_excess_w", max_excess);
    r.metric("max_prediction_difference_w", max_power_difference);
    r.metric("max_uniform_scale_difference_nm", max_torque_difference);
    r.metric("fresh_wheel_commands", fresh_wheel_commands);
    r.metric("max_wire_torque_difference_nm", max_wire_difference);
    r.metric("terminal_error_tolerance_percent", coefficient_tolerance_percent);
    r.metric("identification_warmup_ms", identification_warmup_ms);
    r.metric("steady_accepted_samples_80w", steady_accepted[0]);
    r.metric("steady_accepted_samples_45w", steady_accepted[1]);
    r.check(elapsed_us == 3000000 && safe_steps == 3000, "整车在线运行了三千个一毫秒的功率控制周期。");
    r.check(valid, "各周期使用指定预算，各轮力矩和预测值有限，缩放比例介于零和一之间。");
    r.check(accepted > 0 && max_noise > 0.003 && max_noise < 0.0041,
            "接纳样本中的实测功率含有四毫瓦峰值的测量纹波。");
    r.check(steady_accepted[0] > 0 && steady_accepted[1] > 0, "预热后两档预算下均有新的辨识样本被接纳。");
    r.check(limited_steps[0] > 0 && limited_steps[1] > 0, "两档预算均产生了有效的非零力矩限幅。");
    r.check(scale_at_step[1] > 0.0f && scale_at_step[1] < scale_at_step[0],
            "预算从八十瓦降至四十五瓦的首个周期就采用了更小的缩放比例。");
    r.check(max_excess <= 0.001, "独立复算功率和模块报告的功率均未超过当周期预算一毫瓦以上。");
    r.check(max_power_difference <= 0.001, "四轮功率独立复算与生产限幅器的预测相差不超过一毫瓦。");
    r.check(max_torque_difference <= 1.0e-6, "四轮输出均等于本轮请求力矩乘以同一缩放比例，误差不超过一微牛米。");
    r.check(fresh_wheel_commands == 12000 && max_wire_difference <= 1.0 / rig.raw_per_nm + 1.0e-6,
            "四轮每个周期均收到新的限幅命令，线上转矩与浮点输出的差值不超过一个协议量化单位。");
    friction.report(r, "friction", "摩擦系数");
    copper.report(r, "copper", "铜损系数");
}

using Scenario = void (*)(VirtualRobotRig &, Report &);
struct Case { const char *name; Scenario run; };
const Case cases[] = {
    {"normal_boot_and_spin_cruise", test_cruise},
    {"single_motor_disconnect_and_recovery", test_disconnect},
    {"power_brownout_and_compound_fault", test_brownout},
    {"can_bus_backpressure_isolation", test_backpressure},
    {"power_control_rls_and_budget_cap", test_power},
    {"health_seqlock_and_stale_guard", test_seqlock},
    {"profile_and_crash_relay", test_profile_and_fault}
};
}

int main(int argc, char **argv)
{
    if (argc != 3) return 2;
    const auto selected = std::find_if(std::begin(cases), std::end(cases),
        [&](const Case &entry) { return entry.name == std::string(argv[1]); });
    if (selected == std::end(cases)) return 2;
    Report report;
    std::string error;
    try
    {
        VirtualRobotRig rig;
        if (!rig.init())
            throw std::runtime_error("生产驱动或控制模块初始化失败。");
        selected->run(rig, report);
    }
    catch (const std::exception &exception)
    {
        error = exception.what();
        std::cerr << error << '\n';
    }
    const char *status = !error.empty() ? "error" : report.failures ? "failed" : "passed";
    json::object result{{"name", selected->name}, {"status", status},
        {"assertion_count", report.checks.size()}, {"failed_assertions", report.failures},
        {"assertions", std::move(report.checks)}, {"metrics", std::move(report.metrics)},
        {"discovered_findings", std::move(report.findings)}};
    if (!error.empty()) result["error"] = error;
    std::ofstream out(argv[2]);
    out << json::serialize(result) << '\n';
    out.close();
    return !out || !error.empty() ? 2 : report.failures != 0;
}

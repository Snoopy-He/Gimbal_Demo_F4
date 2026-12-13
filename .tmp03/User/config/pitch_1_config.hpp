#pragma once
#include "driver/dm_axis.hpp"
#include "config/remote_config.hpp"

// 第一俯仰轴：型号、ID、量程、方向与限位均须实车核实。
namespace pitch_1_config
{
inline constexpr float kVisionSign = -1.0f; // 视觉 pitch 正方向(+Y)到编码器正方向(-Y)的映射，首次须架空核对。
static_assert(kVisionSign == 1.0f || kVisionSign == -1.0f);
inline constexpr dm_pitch_config::MotorConfig kAxis{
    .imu_limit = true, // 2026-11-12 已完成 IMU 方向、编码器方向和限位标定。
    .imu_timeout_ms = 20u,          // IMU 角速度超时，ms。
    .feedback_timeout_ms = 100u,    // 电机反馈超时，ms。
    .mode_retry_ms = 150u,          // 使能或失能命令重试间隔，ms。
    .max_temperature_c = 70u,       // 电机或驱动器过温阈值，℃。
    .stick_deadband = 0.05f,        // 遥控摇杆死区。
    .control_enabled = true,         // 启用 pitch1 4310。
    .motor_id = 0x05u,              // 4310 电机控制 ID，已确认。
    .feedback_id = 0x63u,          // 参考工程的主控反馈 ID，需与电机实际配置一致。
    .actual_ratio = 10.0f,         // 总减速比占位，需匹配模块型号定义。
    .init_pos_deg = 0.0f,          // 电机反馈角度偏置，deg。
    .p_max = 12.5f,                // 参考工程 4310 的位置编码范围，rad；启用前核对电机。
    .v_max = 30.0f,                // 参考工程 4310 的速度编码范围，rad/s；启用前核对电机。
    .t_max = 10.0f,                // 参考工程 4310 的力矩编码范围，Nm；启用前核对电机。
    .feedback_topic = "/pitch_1/fb", // 电机反馈主题。
    .command_topic = "/pitch_1/cmd", // 电机命令主题。
    .rc_channel = drv::kUseEt08a ? 3 : -1, // 天地飞 CH3；DT7 沿用未分配。
    .direction = 1.0f,             // 摇杆正方向，待核对。
    .minimum_deg = -98.34f,        // 2026-11-12 实测编码器软限位下限，deg。
    .maximum_deg = -60.0f,        // 2026-11-12 实测编码器软限位上限，deg。
    .remote_speed_dps = 120.0f,    // 满杆目标变化率，deg/s。
    .imu_axis = 1,                 // 主轴 Y；闭环使用二轴标定转换后的速度。
    .imu_sign = -1.0f,             // 编码器正向约为 IMU -Y。
    .remote_pid = {                 // 遥控 PID；后续手动调节这一组。
        .position_kp = 32.0f, .position_ki = 0.0f, .position_kd = 0.0f,
        .position_integral_limit = 50.0f, .max_speed_dps = 500.0f,
        .speed_kp = 1.2f, .speed_ki = 7.0f, .speed_kd = 0.005f,
        .speed_integral_limit = 50.0f},
    .vision_pid = {                 // 自瞄 PID；初值复制遥控 PID。
        .position_kp = 32.0f, .position_ki = 0.0f, .position_kd = 0.0f,
        .position_integral_limit = 50.0f, .max_speed_dps = 500.0f,
        .speed_kp = 1.2f, .speed_ki = 7.0f, .speed_kd = 0.005f,
        .speed_integral_limit = 50.0f},
    .torque_limit_nm = 10.0f,      // 参考工程总力矩上限，Nm；实际使用前按负载整定。
    .torque_step_nm = 1.0f};       // 每周期最大力矩变化，Nm。


// 角度—力矩补偿；x 为电机编码器角度 rad，系数顺序为 x^4 至常数项。
inline constexpr drv::CompensationConfig kCompensation{
    .input = drv::CompensationInput::Position,
    .enabled = true,
    .coefficients = {13.254985f, 81.233902f, 183.11418f, 180.45325f, 66.034443f},
    .reverse_coefficients = {49.114155f, 276.64215f, 576.58380f, 526.32141f, 176.86208f},
    .minimum = -1.7016960f,        // 实测共同覆盖下限：-97.5 deg。
    .maximum = -1.1082841f,        // 实测共同覆盖上限：-63.5 deg。
    .transition_speed = 0.00872665f, // 方向曲线过渡速度：0.5 deg/s。
    .torque_limit = 1.0f,          // 拟合峰值约 0.732 Nm，保留余量。
    .torque_slew = 5.0f};          // 方向切换时限制补偿变化率，Nm/s。
}

#pragma once
#include <cstdint>
#include "config/remote_config.hpp"
#include "driver/dji_axis.hpp"

// yaw1 使用 GM6020。
namespace yaw_config
{
inline constexpr float kVisionSign = 1.0f; // 视觉 yaw 正方向到 yaw1 编码器正方向的映射。
static_assert(kVisionSign == 1.0f || kVisionSign == -1.0f);
inline constexpr dji_axis_config::MotorConfig kAxis{
    .imu_limit = false,     // IMU、限位方案及电机参数确认后设为 true。
    .control_enabled = false,         // true 启用 yaw1 控制，false 仅观测。
    .motor_id = 1u,                    // 参考工程的旧 6020 ID；须核对实物。
    .actual_ratio = 1.0f,              // 6020 无外部减速。
    .init_pos_deg = 0.0f,              // 编码器逻辑偏置，deg。
    .feedback_topic = "/yaw/fb",       // 电机反馈主题。
    .command_topic = "/yaw/cmd",       // 电机力矩主题。
    .rc_channel = drv::kUseEt08a ? 2 : 0, // 天地飞 CH4；DT7 右摇杆左右。
    .direction = -1.0f,                // 延用旧工程方向，须实测。
    .remote_speed_dps = 120.0f,        // 延用旧工程满杆目标变化率，deg/s。
    .limit_enabled = false,            // 延用旧工程无 yaw 软限位。
    .minimum_deg = 0.0f, .maximum_deg = 0.0f, // 限位未启用。
    .feedback_timeout_ms = 100u,       // 电机反馈超时，ms。
    .max_temperature_c = 70u,          // 温度阈值，℃。
    .stick_deadband = 0.05f,           // 摇杆死区。
    .remote_pid = {                    // 遥控 PID。
        .position_kp = 12.0f, .position_ki = 0.0f, .position_kd = 0.0f,
        .position_integral_limit = 20.0f * 0.017453292f, .max_speed_dps = 250.0f,
        .speed_kp = 0.9f, .speed_ki = 0.2f, .speed_kd = 0.0f,
        .speed_integral_limit = 0.3f},
    .vision_pid = {                    // 自瞄 PID；初值复制遥控 PID。
        .position_kp = 12.0f, .position_ki = 0.0f, .position_kd = 0.0f,
        .position_integral_limit = 20.0f * 0.017453292f, .max_speed_dps = 250.0f,
        .speed_kp = 0.9f, .speed_ki = 0.2f, .speed_kd = 0.0f,
        .speed_integral_limit = 0.3f},
    .torque_limit_nm = 2.223f,         // 运行力矩上限，Nm。
    .maximum_torque_nm = 2.223f,       // 原工程 6020 电机模型上限，Nm。
    .torque_step_nm = 0.04f,           // 每 1 ms 周期力矩变化上限，Nm。
    .imu_axis = -1,                    // IMU 测速轴，待确认。
    .imu_timeout_ms = 20u,             // IMU 速度超时，ms。
    .imu_sign = 1.0f,                  // IMU 速度符号，待确认。
    .velocity_feedforward_gain = 1.0f}; // 原参考速度前馈参数，当前双环未接入。


// 角速度—力矩补偿；系数和拟合范围留待实测填写。
inline constexpr drv::CompensationConfig kCompensation{
    .input = drv::CompensationInput::Velocity,
    .enabled = false,              // 拟合前关闭。
    .coefficients = {},            // 系数：四次项至常数项。
    .reverse_coefficients = {},    // yaw 使用一条有符号速度曲线。
    .minimum = 0.0f, .maximum = 0.0f, // 拟合速度范围，rad/s。
    .transition_speed = 0.0f,      // yaw 不使用。
    .torque_limit = 0.0f,          // 补偿力矩上限，Nm。
    .torque_slew = 0.0f};          // 补偿变化率，Nm/s。
}


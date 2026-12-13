#pragma once
#include "driver/dm_axis.hpp"
#include "config/remote_config.hpp"

// yaw2 使用 4310，接 CAN1；MIT 编码参数来自参考工程的 yaw 配置。
namespace yaw_2_config
{
inline constexpr float kVisionSign = 1.0f; // 视觉 yaw 正方向到编码器正方向的映射，待核对。
static_assert(kVisionSign == 1.0f || kVisionSign == -1.0f);
inline constexpr dm_pitch_config::MotorConfig kAxis{
    .imu_limit = true, // 2026-11-12 已完成 IMU 与编码器速度映射标定。
    .imu_timeout_ms = 20u,          // IMU 速度有效时间，ms。
    .feedback_timeout_ms = 100u,    // 电机反馈有效时间，ms。
    .mode_retry_ms = 150u,          // 使能或失能命令重试间隔，ms。
    .max_temperature_c = 70u,      // 电机和驱动温度上限，℃。
    .stick_deadband = 0.05f,        // 遥控摇杆死区。
    .control_enabled = true,         // true 启用 yaw2 控制，false 仅观测。
    .motor_id = 0x06u,              // 参考工程 yaw 的 MIT 控制 ID。
    .feedback_id = 0x62u,           // 参考工程 yaw 的主控反馈 ID。
    .actual_ratio = 10.0f,          // 模块定义的内置减速比；暂按无外部减速。
    .init_pos_deg = 0.0f,           // 编码器位置偏置，deg。
    .p_max = 3.14f,                 // 电机端实际 MIT 位置编码量程，rad。
    .v_max = 30.0f,                 // MIT 速度编码量程，rad/s。
    .t_max = 10.0f,                 // MIT 力矩编码量程，Nm。
    .feedback_topic = "/yaw_2/fb",  // 电机反馈主题。
    .command_topic = "/yaw_2/cmd",  // 电机命令主题。
    .rc_channel = drv::kUseEt08a ? 2 : 0, // 天地飞 CH4，DT7 右摇杆左右。
    .direction = -1.0f,             // 摇杆正方向，待核对。
    .minimum_deg = 0.0f,             // yaw2 不启用软限位，该值不参与控制。
    .maximum_deg = 0.0f,             // yaw2 不启用软限位，该值不参与控制。
    .remote_speed_dps = 200.0f,      // 满杆目标角变化速度，deg/s。
    .imu_axis = 2,                   // 主轴 Z；闭环使用二轴标定转换后的速度。
    .imu_sign = 1.0f,                // 编码器正向约为 IMU +Z。
    .remote_pid = {                   // 遥控 PID。
        .position_kp = 30.0f, .position_ki = 0.0f, .position_kd = 0.0f,
        .position_integral_limit = 0.0f, .max_speed_dps = 200.0f,
        .speed_kp = 0.72f, .speed_ki = 5.5f, .speed_kd = 0.0f,
        .speed_integral_limit = 0.065f},
    .vision_pid = {                   // 自瞄 PID；初值复制遥控 PID。
        .position_kp = 30.0f, .position_ki = 0.0f, .position_kd = 0.0f,
        .position_integral_limit = 0.0f, .max_speed_dps = 200.0f,
        .speed_kp = 0.72f, .speed_ki = 5.5f, .speed_kd = 0.0f,
        .speed_integral_limit = 0.065f},
    .torque_limit_nm = 10.0f,        // 软件总力矩上限，Nm。
    .torque_step_nm = 5.0f,          // 每 1 ms 的最大力矩变化，Nm。
    .unwrap_position = true,         // 按 2×PMAX 周期连续展开编码器反馈（保留供观测/底盘使用）。
    .limit_enabled = false,          // yaw2 不启用位置软限位。
    .use_imu_position = true};       // yaw2 位置外环使用 IMU 世界系连续 yaw，与底盘小陀螺解耦。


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

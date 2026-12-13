#pragma once
#include "driver/dm_axis.hpp"
#include "config/remote_config.hpp"

// 第二俯仰轴：型号、ID、量程、方向与限位均须实车核实。
namespace pitch_2_config
{
inline constexpr dm_pitch_config::MotorConfig kAxis{
    .imu_limit = false, // IMU、限位及电机参数确认后设为 true。
    .imu_timeout_ms = 20u,          // IMU 角速度超时，ms。
    .feedback_timeout_ms = 100u,    // 电机反馈超时，ms。
    .mode_retry_ms = 150u,          // 使能或失能命令重试间隔，ms。
    .max_temperature_c = 70u,       // 电机或驱动器过温阈值，℃。
    .stick_deadband = 0.05f,        // 遥控摇杆死区。
    .control_enabled = false,        // 4340 保留配置，当前不参与控制。
    .motor_id = 0x01u,              // 4340 电机控制 ID，已确认。
    .feedback_id = 0x11u,          // 4340 主控反馈 ID。
    .actual_ratio = 40.0f,         // 电机自带减速比 40，无外部减速。
    .init_pos_deg = 0.0f,          // 电机反馈角度偏置，deg。
    .p_max = 12.5f,                // 4340 位置编码范围，rad。
    .v_max = 10.0f,                // 4340 速度编码范围，rad/s。
    .t_max = 28.0f,                // 4340 力矩编码范围，Nm；非控制限幅。
    .feedback_topic = "/pitch_2/fb", // 电机反馈主题。
    .command_topic = "/pitch_2/cmd", // 电机命令主题。
    .rc_channel = drv::kUseEt08a ? -1 : 1, // 天地飞暂不遥控；DT7 保留右摇杆上下。
    .direction = 1.0f,             // 摇杆正方向，待核对。
    .minimum_deg = -170.0f,        // 无负载测试暂用下限，deg；非装车机械限位。
    .maximum_deg = 170.0f,         // 无负载测试暂用上限，deg；注意编码器回绕。
    .remote_speed_dps = 120.0f,     // 满杆目标变化率，deg/s；可按手感调整。
    .imu_axis = -1,                // IMU 测速轴，待实测确认。
    .imu_sign = 1.0f,              // IMU 测速方向，待实测确认。
    .remote_pid = {                 // 遥控 PID；后续手动调节这一组。
        .position_kp = 5.0f, .position_ki = 0.0f, .position_kd = 0.0f,
        .position_integral_limit = 5.0f, .max_speed_dps = 300.0f,
        .speed_kp = 5.0f, .speed_ki = 0.01f, .speed_kd = 0.0f,
        .speed_integral_limit = 20.0f},
    .vision_pid = {                 // 自瞄 PID；初值复制遥控 PID。
        .position_kp = 5.0f, .position_ki = 0.0f, .position_kd = 0.0f,
        .position_integral_limit = 5.0f, .max_speed_dps = 300.0f,
        .speed_kp = 5.0f, .speed_ki = 0.01f, .speed_kd = 0.0f,
        .speed_integral_limit = 20.0f},
    .torque_limit_nm = 8.0f,       // 无负载测试总力矩限幅，Nm。
    .torque_step_nm = 0.05f};      // 每 1 ms 控制周期最大力矩变化，Nm。


// 角度—力矩补偿；系数和拟合范围留待实测填写。
inline constexpr drv::CompensationConfig kCompensation{
    .input = drv::CompensationInput::Position,
    .enabled = false,              // 拟合前关闭。
    .coefficients = {},            // 正方向系数：四次项至常数项。
    .reverse_coefficients = {},    // 负方向系数：四次项至常数项。
    .minimum = 0.0f, .maximum = 0.0f, // 拟合角度范围，rad。
    .transition_speed = 0.0f,      // 方向切换过渡速度，rad/s。
    .torque_limit = 0.0f,          // 补偿力矩上限，Nm。
    .torque_slew = 0.0f};          // 补偿变化率，Nm/s。
}

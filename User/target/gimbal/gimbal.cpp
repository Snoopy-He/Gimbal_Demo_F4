#include "gimbal.hpp"
#include "imu.hpp"
#include "motor.hpp"

#include <cmath>
#include <cstdint>

namespace gimbal {
namespace {

axis::Config_t YawAxisConfig() {
    axis::Config_t config{};
    motor::Config_t& motor_config = config.motor_config;

    motor_config.motor_type = motor::MotorType_t::DM_J4310;
    motor_config.dm_control_mode = DMMotor::ControlMode::MIT;
    motor_config.fb_topic = "/yaw/fb";
    motor_config.cmd_topic = "/yaw/cmd";
    motor_config.queue_depth = 8;
    motor_config.Control_Mode = motor::ControlMode_t::POSITION;
    motor_config.angle_source = motor::LoopSource_t::IMU;
    motor_config.pos_kp = 50.0f;
    motor_config.pos_ki = 0.0f;
    motor_config.pos_kd = 0.0f;
    motor_config.pos_i_limit = 0.0f;
    motor_config.Max_Speed = 10000.0f;    
    motor_config.spd_kp = 1.2f;
    motor_config.spd_ki = 0.12f;
    motor_config.spd_kd = 0.0f;
    motor_config.spd_i_limit = 1000.0f;
    motor_config.Max_Torque = 10.0f;
    motor_config.Max_Temperature = 80.0f;
    motor_config.Feedback_Timeout_MS = 100;

    config.IMU_Polarity = 1.0f;
    config.Min_Angle_ = -3.1415926f;
    config.Max_Angle_ = 3.1415926f;
    config.Remote_Polarity = -1.0f;
    config.Control_Sensitivity = 0.02f;
    return config;
}

axis::Config_t PitchAxisConfig() {
    axis::Config_t config{};
    motor::Config_t& motor_config = config.motor_config;

    motor_config.motor_type = motor::MotorType_t::DM_J4310;
    motor_config.dm_control_mode = DMMotor::ControlMode::MIT;
    motor_config.fb_topic = "/pitch/fb";
    motor_config.cmd_topic = "/pitch/cmd";
    motor_config.queue_depth = 8;
    motor_config.Control_Mode = motor::ControlMode_t::POSITION;
    motor_config.angle_source = motor::LoopSource_t::IMU;
    motor_config.pos_kp = 50.0f;
    motor_config.pos_ki = 0.0f;
    motor_config.pos_kd = 0.0f;
    motor_config.pos_i_limit = 0.0f;
    motor_config.Max_Speed = 10000.0f;
    motor_config.spd_kp = 4.0f;
    motor_config.spd_ki = 0.9f;
    motor_config.spd_kd = 0.0f;
    motor_config.spd_i_limit = 10000.0f;
    motor_config.Max_Torque = 10.0f;
    motor_config.Max_Temperature = 80.0f;
    motor_config.Feedback_Timeout_MS = 100;

    config.IMU_Polarity = -1.0f;
    config.Min_Angle_ = -0.26f;
    config.Max_Angle_ = 0.44f;
    config.Remote_Polarity = 1.0f;
    config.Control_Sensitivity = 0.02f;
    return config;
}

}  // namespace

bool Gimbal_C::Gimbal_Init(uint32_t now_ms) {
    // 先等到第一帧 IMU，轴的初始目标才会等于上电时刻的真实姿态
    if (!Gimbal_GetIMU(now_ms)) return false;

    if (!Yaw_Axis_) Yaw_Axis_ = std::make_unique<axis::Axis_C>(YawAxisConfig());
    if (!Pitch_Axis_) Pitch_Axis_ = std::make_unique<axis::Axis_C>(PitchAxisConfig());

    const bool yaw_ready = Yaw_Axis_->Axis_Init(now_ms, &Yaw_IMU_);
    const bool pitch_ready = Pitch_Axis_->Axis_Init(now_ms, &Pitch_IMU_);
    if (!yaw_ready || !pitch_ready) return false;

    yaw_target_ = 0.0f;
    pitch_target_ = 0.0f;
    last_target_ms_ = now_ms;
    target_received_ = false;
    initialized_ = true;
    return true;
}

bool Gimbal_C::Gimbal_GetTargets(uint32_t now_ms) {
    const bool online = Remote_.Update(now_ms);
    if (online) {
        const remote::RemoteInput& input = Remote_.GetRemote();
        yaw_target_ = input.ch[0];
        pitch_target_ = input.ch[1];
    } else {
        // 掉线：输入清零 = 轴目标角不动，原地保持（不释放、不回中）
        yaw_target_ = 0.0f;
        pitch_target_ = 0.0f;
    }

    if (online != remote_online_) {
        remote_online_ = online;   // 掉线/恢复的边沿，可在这里打印或计数
    }

    last_target_ms_ = now_ms;
    target_received_ = true;
    return true;
}

bool Gimbal_C::Gimbal_GetIMU(uint32_t now_ms){
    if (!IMU_.Update(now_ms)) return false;          // 没有新帧就保留上一帧，不写 0

    const imu::EulerAngles_t& euler_angle = IMU_.GetEulerAngles();
    Yaw_IMU_.Angle = euler_angle.Yaw_Angle;
    Yaw_IMU_.Speed = euler_angle.Yaw_Speed;
    Pitch_IMU_.Angle = euler_angle.Pitch_Angle;
    Pitch_IMU_.Speed = euler_angle.Pitch_Speed;
    imu_received_ = true;
    return true;
}

bool Gimbal_C::Gimbal_SafetyCheck(uint32_t now_ms) {
    if (!initialized_) {
        yaw_target_ = 0.0f;
        pitch_target_ = 0.0f;
        return false;
    }

    const bool target_fresh =
        target_received_ && (now_ms - last_target_ms_ <= target_timeout_ms_);
    const bool yaw_ready = Yaw_Axis_->IsReady();
    const bool pitch_ready = Pitch_Axis_->IsReady();

    if (!remote_online_ || !target_fresh || !yaw_ready || !pitch_ready) {
        yaw_target_ = 0.0f;
        pitch_target_ = 0.0f;
        Yaw_Axis_->SetProtect(true); 
        Pitch_Axis_->SetProtect(true);
        return false;
    }

    Yaw_Axis_->SetProtect(false); 
    Pitch_Axis_->SetProtect(false);
    return true;
}

void Gimbal_C::Gimbal_Loop(uint32_t now_ms) {
    if (!initialized_) return;

    Gimbal_GetTargets(now_ms);
    Gimbal_GetIMU(now_ms);
    Gimbal_SafetyCheck(now_ms);
    
    Pitch_Axis_->SetTorqueFeedforward(1.5*std::cos(Pitch_IMU_.Angle));   //pitch重力补偿前馈（临时）
    Yaw_Axis_->Axis_Loop(yaw_target_, now_ms, &Yaw_IMU_);
    Pitch_Axis_->Axis_Loop(pitch_target_, now_ms, &Pitch_IMU_);
}

const motor::Feedback_t* Gimbal_C::GetYawFeedback() const {
    return Yaw_Axis_ ? &Yaw_Axis_->GetFeedback() : nullptr;
}

const motor::Feedback_t* Gimbal_C::GetPitchFeedback() const {
    return Pitch_Axis_ ? &Pitch_Axis_->GetFeedback() : nullptr;
}

const imu::EulerAngles_t* Gimbal_C::GetEulerAngles() const {
    return &IMU_.GetEulerAngles();
}

float Gimbal_C::GetYawTargetAngle() const {
    return Yaw_Axis_->GetTargetAngle();
}

float Gimbal_C::GetYawCommandTorque() const {
    return Yaw_Axis_->GetTorqueCommand();
}

float Gimbal_C::GetRemoteYawInput() const {
    return yaw_target_;
}

float Gimbal_C::GetPitchPIDOutput() const {
    return Pitch_Axis_ ? Pitch_Axis_->GetPIDOutput() : 0.0f;
}

float Gimbal_C::GetPitchCommandTorque() const {
    return Pitch_Axis_ ? Pitch_Axis_->GetTorqueCommand() : 0.0f;
}
}  // namespace gimbal

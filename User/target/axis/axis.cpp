#include "axis.hpp"

#include <algorithm>
#include <cmath>

namespace axis {
namespace {

motor::Config_t AxisConfigSet(const Config_t& config) {
    motor::Config_t motor_config = config.motor_config;
    return motor_config;
}

}  // namespace

// 把角度归一化到 (-pi, pi]
float Axis_C::Wrap2Pi(float angle) {
    return std::remainder(angle, static_cast<float>(LibXR::TWO_PI));
}

// 把角度归一化到 [0, 2*pi)，只用于区间判断
float Axis_C::WrapPositive(float angle) {
    float wrapped = std::fmod(angle, static_cast<float>(LibXR::TWO_PI));
    if (wrapped < 0.0f) {wrapped += static_cast<float>(LibXR::TWO_PI);}
    return wrapped;
}

Axis_C::Axis_C(const Config_t& config)
    : Motor_(AxisConfigSet(config)),Config_(config) {
    ASSERT(Config_.Max_Target_Speed_ > 0.0f);

    Config_.Min_Angle_ = Wrap2Pi(Config_.Min_Angle_);
    Config_.Max_Angle_ = Wrap2Pi(Config_.Max_Angle_);

    const float raw_width = Config_.Max_Angle_ - Config_.Min_Angle_;
    Unlimited_ = (raw_width >= static_cast<float>(LibXR::TWO_PI));
    Width_ = Unlimited_ ? static_cast<float>(LibXR::TWO_PI)
                        : WrapPositive(raw_width);
}

bool Axis_C::Axis_Init(uint32_t now_ms, const IMU_Data_t* imu_data) {
    const bool ready = Motor_.RefreshFeedback(now_ms);
    const bool is_dm = motor::Motor_C::ManufacturerTypeSet(
        Config_.motor_config.motor_type) == motor::ManufacturerType_t::DM;
    const bool one_to_four = Motor_.IsDmOneToFour();
    if (one_to_four) {
        const auto fault = Motor_.GetFault();
        if (fault == motor::Fault_t::OVERTEMP) {
            return false;
        }
        // Keep the current command fresh while either axis is initializing.
        // A zero-current frame can start feedback without requesting motion.
        if (!Enabled_Requested_ || now_ms - Last_Enable_Request_Ms_ >= 10U) {
            Motor_.Enable();
            Enabled_Requested_ = true;
            Last_Enable_Request_Ms_ = now_ms;
        }
    } else if (is_dm && !Initialized_) {
        // A disabled DM motor may not send feedback until it receives ENABLE.
        // Do not run the position loop until fresh feedback confirms enable.
        const auto fault = Motor_.GetFault();
        if (fault == motor::Fault_t::OVERTEMP) {
            return false;
        }
        if (!ready || !Motor_.IsFeedbackEnabled()) {
            if (!Enabled_Requested_ || now_ms - Last_Enable_Request_Ms_ >= 500U) {
                Motor_.Enable();
                Enabled_Requested_ = true;
                Last_Enable_Request_Ms_ = now_ms;
            }
            return false;
        }
    }
    if (!ready) return false;

    if (imu_data != nullptr) {
        ReceiveIMUFeedback(imu_data);
        Motor_.SetExternalAngle(IMU_Data_.Angle);
        Motor_.SetExternalSpeed(IMU_Data_.Speed);
    }

    if (!Initialized_) {
        Target_Angle_ = Motor_.SetCurrentAngle();   // ← 现在拿到的才是真实角
        if (!is_dm || !Enabled_Requested_) Motor_.Enable();
        Initialized_ = true;
    }
    Last_Update_Ms_ = now_ms;
    return true;
}

bool Axis_C::InRange(float angle_rad) const {                       //判断是否在范围内
    if (Unlimited_) return true;
    return WrapPositive(angle_rad - Config_.Min_Angle_) <= Width_;
}

float Axis_C::ClampToRing(float angle_rad){    //越界就近吸附
    if (Unlimited_) return Wrap2Pi(angle_rad);

    constexpr float kHysteresis = 0.02f;   // ~1.1°，退出回差
    constexpr float kEncSign    = -1.0f;   // 编码器增量方向 / 闭环角增量方向

    const float enc = Motor_.GetFeedback().Angle;

    switch (LimitState_) {
        case LimitState_t::Normal:
            if (enc >= Config_.Max_Angle_)      LimitState_ = LimitState_t::OverMax;
            else if (enc <= Config_.Min_Angle_) LimitState_ = LimitState_t::UnderMin;
            break;
        case LimitState_t::OverMax:
            if (enc < Config_.Max_Angle_ - kHysteresis) LimitState_ = LimitState_t::Normal;
            break;
        case LimitState_t::UnderMin:
            if (enc > Config_.Min_Angle_ + kHysteresis) LimitState_ = LimitState_t::Normal;
            break;
    }

    if (LimitState_ == LimitState_t::Normal) return angle_rad;

    // 限位态：把目标增量限制在编码器剩余行程内，只放行往内走
    const float delta_enc = (angle_rad - IMU_Data_.Angle) * kEncSign;
    float target_enc = enc + delta_enc;
    if (LimitState_ == LimitState_t::OverMax) {
        target_enc = std::min(target_enc, Config_.Max_Angle_);
    } else {
        target_enc = std::max(target_enc, Config_.Min_Angle_);
    }
    return IMU_Data_.Angle + (target_enc - enc) * kEncSign;
}

void Axis_C::Axis_Loop(float normalized_input, uint32_t now_ms, IMU_Data_t* imu_data) {
    if (!Initialized_) {return;}
    ReceiveIMUFeedback(imu_data);
    
    const uint32_t elapsed_ms = std::min<uint32_t>(now_ms - Last_Update_Ms_,10U);
    Last_Update_Ms_ = now_ms;

    if (Protect_){
        MotorClear(now_ms);
        Target_Angle_ = ClampToRing(IMU_Data_.Angle);
        return;
    }

    normalized_input = std::clamp(normalized_input, -1.0f, 1.0f);
    Target_Angle_ += normalized_input * Config_.Max_Target_Speed_ * static_cast<float>(elapsed_ms) * Config_.Control_Sensitivity * Config_.Remote_Polarity;
    Target_Angle_ = ClampToRing(Target_Angle_);

    Motor_.SetExternalAngle(IMU_Data_.Angle);
    Motor_.SetExternalSpeed(IMU_Data_.Speed);
    Motor_.SetSpeedFeedforward(Speed_Forward_);
    Motor_.SetTorqueFeedforward(Torque_Forward_);

    Motor_.Motor_Loop(Target_Angle_, now_ms);
}

void Axis_C::MotorClear(uint32_t now_ms){
    Motor_.Clear(now_ms);
}

bool Axis_C::IsReady() const {
    return Motor_.IsReady();
}

void Axis_C::SetSpeedFeedforward(float speed){
    Speed_Forward_ = speed;
}

void Axis_C::SetTorqueFeedforward(float torque){
    Torque_Forward_ = torque;
}

const motor::Feedback_t& Axis_C::GetFeedback() const {
    return Motor_.GetFeedback();
}

float Axis_C::GetTorqueCommand() const {
    return Motor_.GetTorqueCommand();
}

}  // namespace axis

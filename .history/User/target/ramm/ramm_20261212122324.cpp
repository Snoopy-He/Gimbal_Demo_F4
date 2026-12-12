#include "ramm.hpp"

#include <algorithm>
#include <cmath>

namespace ramm {

Ramm_C::Ramm_C(const Config_t& config)
    : config_(config), motor_(config.motor_config) {
    ASSERT(config_.Rad_Per_Ball_ > 0.0f);
    ASSERT(config_.Rad_Per_Ball_ < 3.1415927f);   // 超过半圈，"最短路径"会走反
    ASSERT(config_.Direction_ != 0.0f);
    ASSERT(config_.Shot_Tolerance_ > 0.0f);
    ASSERT(config_.motor_config.Control_Mode == motor::ControlMode::POSITION);
    ASSERT(config_.motor_config.angle_source == motor::LoopSource::ENCODER);
}

bool Ramm_C::Init(uint32_t now_ms) {
    if (!motor_.RefreshFeedback(now_ms)) return false;

    if (!initialized_) {
        shot_target_ = motor_.SetCurrentAngle();   // ← 关键：锁在当前位置
        unjam_target_ = shot_target_;
        state_start_ms_ = now_ms;
        last_shot_ms_ = now_ms;
        initialized_ = true;
    }

    motor_.Enable();
    return true;
}

void Ramm_C::FireOnce() { Mode_ = Mode::Single; }
void Ramm_C::FireContinous() {Mode_ = Mode::Continous;}
void Ramm_C::Fire(){Firing_ = true;}
void Ramm_C::Ceasefire(){Firing_ = false;}

void Ramm_C::EmergencyStop() {
    firing_ = false;
    pending_shot_ = false;
    motor_.Enable();
    state_ = State::Fault;
}

void Ramm_C::ClearFault(uint32_t now_ms) {
    motor_.ClearFault();
    shot_target_ = motor_.SetCurrentAngle();
    jam_retry_ = 0;
    state_start_ms_ = now_ms;
    state_ = State::Idle;
    motor_.Enable();
}

void Ramm_C::Loop(uint32_t now_ms) {
    if (!initialized_) return;

    if (!motor_.IsReady()) {                       // 丢反馈 / 过温：由 Motor 内部清零扭矩
        state_ = State::Fault;
        motor_.Motor_Loop(0.0f, now_ms);
        return;
    }

    switch (state_) {
        case State::Fault:
            motor_.Motor_Loop(0.0f, now_ms);
            return;

        case State::Idle: {   //待发
            if ((pending_shot_ || firing_) &&
                now_ms - last_shot_ms_ >= config_.Shot_Interval_MS_) {
                pending_shot_ = false;
                StartShot(now_ms);
            }
            motor_.Motor_Loop(shot_target_, now_ms);   // 原地保持
            return;
        }

        case State::ON: {    //供弹
            const float error =
                (shot_target_ - motor_.SetCurrentAngle()) * config_.Direction_;
            const uint32_t elapsed = now_ms - state_start_ms_;

            if (error <= config_.Shot_Tolerance_) {                 // 到位
                ++shot_count_;
                jam_retry_ = 0;
                last_shot_ms_ = now_ms;
                state_ = State::Idle;
            } else if ((IsJammed() && elapsed >= config_.Jam_Detect_MS_) ||
                       elapsed >= config_.Shot_Timeout_MS_) {       // 卡弹
                StartUnjam(now_ms);
            }
            motor_.Motor_Loop(shot_target_, now_ms);
            return;
        }

        case State::Stuck: {    //反拨
            const bool done =
                std::abs(unjam_target_ - motor_.SetCurrentAngle()) < config_.Shot_Tolerance_;
            if (done || now_ms - state_start_ms_ >= config_.Unjam_MS_) {
                if (jam_retry_ >= config_.Max_Jam_Retry_) {
                    state_ = State::Fault;
                    motor_.Enable();
                } else {
                    state_ = State::Idle;
                    last_shot_ms_ = now_ms;                          // 给一点缓冲再续发
                }
            }
            motor_.Motor_Loop(unjam_target_, now_ms);
            return;
        }
    }
}

void Ramm_C::StartShot(uint32_t now_ms) {
    shot_target_ = motor_.SetCurrentAngle()
                 + config_.Direction_ * config_.Rad_Per_Ball_;
    state_ = State::ON;
    state_start_ms_ = now_ms;
}

void Ramm_C::StartUnjam(uint32_t now_ms) {
    ++jam_retry_;
    unjam_target_ = motor_.SetCurrentAngle()
                  - config_.Direction_ * config_.Unjam_Angle_;
    state_ = State::Stuck;
    state_start_ms_ = now_ms;
}

bool Ramm_C::IsJammed() const {
    const float command = std::abs(motor_.GetTorqueCommand());
    const float speed = std::abs(motor_.GetFeedback().Speed);
    return command >= config_.Jam_Torque_Ratio_ * motor_.GetMaxTorque() &&
           speed < config_.Jam_Speed_;
}

bool Ramm_C::IsReady() const {
    return initialized_ && state_ != State::Fault && !firing_ && motor_.IsReady();
}

}  // namespace ramm
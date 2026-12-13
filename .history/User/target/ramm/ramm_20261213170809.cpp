#include "ramm.hpp"

#include <algorithm>
#include <cmath>

namespace ramm {

Ramm_C::Ramm_C(const Config_t& config)
    : config_(config), motor_(config.motor_config) {
    ASSERT(config_.Polarity_ != 0.0f);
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
        last_shot_ms_ = now_ms - shot_interval_ms_;
        initialized_ = true;
    }

    motor_.Enable();
    return true;
}

void Ramm_C::SetFireOnce() { Mode_ = Mode::Single;}
void Ramm_C::SetFireContinous() {Mode_ = Mode::Continous;}
void Ramm_C::Fire(){Firing_ = true;SetFireRateHz(15.0f);}
void Ramm_C::Ceasefire(){Firing_ = false;SetFireRateHz(0.0f);}

void Ramm_C::EmergencyStop() {
    Firing_ = false;
    jam_retry_ = 0;
    State_ = State::Fault;
}

void Ramm_C::ClearFault(uint32_t now_ms) {
    motor_.ClearFault();
    shot_target_ = motor_.SetCurrentAngle();
    jam_retry_ = 0;                                                                         
    state_start_ms_ = now_ms;
    State_ = State::Idle;
    motor_.Enable();
}

void Ramm_C::Loop(uint32_t now_ms) {
    if (!motor_.IsReady()) {                       // 丢反馈 / 过温：由 Motor 内部清零扭矩
        State_ = State::Fault;
        motor_.Motor_Loop(motor_.SetCurrentAngle(), now_ms);
        return;
    }

    switch (State_) {
        case State::Fault:
            motor_.Motor_Loop(motor_.SetCurrentAngle(), now_ms);
            return;

        case State::Idle: {   //预位待发
            //MotorClear();
            //motor_.RefreshFeedback(now_ms);
            if (Firing_) {
                State_ = State::ON;
                shot_target_ = motor_.SetCurrentAngle(); // 从当前角起算一格
                state_start_ms_ = now_ms;
                last_shot_ms_ = now_ms - shot_interval_ms_;
                return;
            }

            if (now_ms - idle_enter_ms_ <= 300){
                motor_.Motor_Loop(shot_target_, now_ms);
            }
            else{
                MotorClear();
            }
            return;
        }

        case State::ON: {    //供弹
            const float error = (shot_target_ - motor_.SetCurrentAngle()) * config_.Polarity_;

            if (!Firing_) {                              // 松扳机：就地停
                State_ = State::Idle;
                idle_enter_ms_ = now_ms;                       // 进入 Idle 计时起点
                motor_.Motor_Loop(shot_target_, now_ms);
                return;
            } else if (now_ms - last_shot_ms_ >= shot_interval_ms_) {
                shot_target_ += config_.Polarity_ * config_.Rad_Per_Ball_;  // 自增一格
                ++shot_count_;
                last_shot_ms_ = now_ms;
            }
            motor_.Motor_Loop(shot_target_, now_ms);
            return;
        }

        case State::Stuck: {    //反拨
            const bool done =
                std::abs(unjam_target_ - motor_.SetCurrentAngle()) < config_.Shot_Tolerance_;
            if (done || now_ms - state_start_ms_ >= config_.Unjam_MS_) {
                if (jam_retry_ >= config_.Max_Jam_Retry_) {
                    State_ = State::Fault;
                    motor_.Enable();
                } else {
                    State_ = State::Idle;
                    last_shot_ms_ = now_ms;                          // 给一点缓冲再续发
                }
            }
            motor_.Motor_Loop(unjam_target_, now_ms);
            return;
        }
    }
}

void Ramm_C::SetFireRateHz(float hz) {
    if (!std::isfinite(hz) || hz < 1.0f) {
        hz = 1.0f;                     // 0/负数/非法值统一按 1 Hz 处理
    }
    const float requested = 1000.0f / hz;

    // 机构物理下限：一个弹位至少要走 Rad_Per_Ball_ / Max_Speed_ 秒
    const float max_speed = config_.motor_config.Max_Speed;
    const float physical_min =
        (max_speed > 0.0f ? config_.Rad_Per_Ball_ / max_speed * 1000.0f : requested);

    const float clamped = std::max(requested, physical_min);
    shot_interval_ms_ = static_cast<uint32_t>(clamped + 0.5f);   // 四舍五入到 ms
}

void Ramm_C::StartShot(uint32_t now_ms) {
    shot_target_ = motor_.SetCurrentAngle()
                 + config_.Polarity_ * config_.Rad_Per_Ball_;
    State_ = State::ON;
    state_start_ms_ = now_ms;
    last_shot_ms_ = now_ms;
}

void Ramm_C::StartUnjam(uint32_t now_ms) {
    ++jam_retry_;
    unjam_target_ = motor_.SetCurrentAngle()
                  - config_.Polarity_ * config_.Rad_Per_Ball_;
    State_ = State::Stuck;
    state_start_ms_ = now_ms;
}

bool Ramm_C::IsJammed() const {
    const float current = std::abs(motor_.GetFeedback().Torque);   // 实际反馈
    const float speed   = std::abs(motor_.GetFeedback().Speed);
    return current >= config_.Jam_Torque_Ratio_ * motor_.GetMaxTorque() &&
           speed < config_.Jam_Speed_;
}

bool Ramm_C::IsReady() const {
    return initialized_ && State_ != State::Fault && !Firing_ && motor_.IsReady();
}

void Ramm_C::MotorClear(uint32_t now_ms){
    motor_.Clear(uint32_t now_ms);
}

}  // namespace ramm
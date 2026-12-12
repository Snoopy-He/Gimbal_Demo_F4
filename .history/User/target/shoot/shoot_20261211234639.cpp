#include "shoot.hpp"

#include <algorithm>
#include <cmath>

namespace shoot {
    
namespace {
Shoot::Config_t ShootConfig() {
    Shoot::Config_t config{};
    auto& left = config.fric_config.motor_left;
    left.motor_type = motor::MotorType_t::M3508;
    left.Control_Mode = motor::ControlMode::SPEED;
    left.fb_topic = "/fric_l/fb";
    left.cmd_topic = "/fric_l/torque_cmd";
    // 左摩擦轮速度环 PID。
    left.spd_kp = 0.1f;
    left.spd_ki = 0.0f;
    left.spd_kd = 0.0f;
    left.spd_i_limit = 0.0f;

    auto& right = config.fric_config.motor_right;
    right.motor_type = motor::MotorType_t::M3508;
    right.Control_Mode = motor::ControlMode::SPEED;
    right.fb_topic = "/fric_r/fb";
    right.cmd_topic = "/fric_r/torque_cmd";
    // 右摩擦轮速度环 PID。
    right.spd_kp = 0.1f;
    right.spd_ki = 0.0f;
    right.spd_kd = 0.0f;
    right.spd_i_limit = 0.0f;

    auto& rammer = config.ramm_config.motor_config;
    rammer.motor_type = motor::MotorType_t::M2006;
    rammer.Control_Mode = motor::ControlMode::POSITION;
    rammer.fb_topic = "/ramm/fb";
    rammer.cmd_topic = "/ramm/torque_cmd";
    // 拨弹盘位置环 PID。
    rammer.pos_kp = 0.0f;
    rammer.pos_ki = 0.0f;
    rammer.pos_kd = 0.0f;
    rammer.pos_i_limit = 0.0f;
    // 拨弹盘速度环 PID。
    rammer.spd_kp = 0.0f;
    rammer.spd_ki = 0.0f;
    rammer.spd_kd = 0.0f;
    rammer.spd_i_limit = 0.0f;

    return config;
}
}  // namespace

Shoot::Shoot() : Shoot(ShootConfig()) {}

Shoot::Shoot(const Config_t& config)
    : config_(config),
      Fric_(config.fric_config),
      Ramm_(config.ramm_config) {
    ASSERT(config_.Fire_Speed_ > 0.0f);
    ASSERT(config_.Ready_Ratio_ > 0.0f && config_.Ready_Ratio_ <= 1.0f);
    ASSERT(config_.Fire_Speed_ <= config_.fric_config.Max_Target_Speed_);
}

bool Shoot::Shoot_Init(uint32_t now_ms) {
    if (!Fric_.Init(now_ms)) return false;      // 先摩擦轮
    if (!Ramm_.Init(now_ms)) return false;  // 再拨弹盘

    if (!initialized_) {
        state_ = State::Disabled;
        state_start_ms_ = now_ms;
        last_shot_count_ = Ramm_.GetShotCount();
        initialized_ = true;
    }
    return true;
}

void Shoot::Shoot_Loop(uint32_t now_ms) {
    if (!Remote_) {
        if (LibXR::Topic::Find("/remote") == nullptr) return;
        Remote_ = std::make_unique<remote::Remote_C<Module::Remote::DT7::Remote>>();
    }
    if (!initialized_ && !Shoot_Init(now_ms)) return;

    Input input{};
    input.rc_online = Remote_->Update(now_ms);
    if (input.rc_online) {
        const auto& channels = Remote_->GetRemote();
        if (channels.s[0] == Module::Remote::DT7::UP) {
            // Remote_C normalizes raw channels by 660.
            input.mode = channels.ch[3] > 600.0f / 660.0f
                ? FireMode::Auto
                : FireMode::FrictionOnly;
        }
    }
    Shoot_Loop(now_ms, input);
}

void Shoot::Shoot_Loop(uint32_t now_ms, const Input& input) {
    if (!initialized_) return;

    const FireMode mode = input.rc_online ? input.mode : FireMode::Safe;
    if (mode != FireMode::Auto || state_ != State::Ready || !Fric_At_Speed()) {
        Ramm_.SetFiring(false);
    }
    if (mode == FireMode::Safe && state_ != State::Fault) {
        Enter(State::Disabled, now_ms);
    }

    // 子层每拍都必须跑，即使整机 Fault（它们内部会输出 0 扭矩）
    Fric_.Loop(now_ms);
    Ramm_.Loop(now_ms);

    // 计数变化用于连发限流
    const uint32_t shots = Ramm_.GetShotCount();
    if (shots != last_shot_count_) {
        const uint32_t delta = shots - last_shot_count_;
        burst_count_ = static_cast<uint8_t>(
            std::min<uint32_t>(static_cast<uint32_t>(burst_count_) + delta, 255U));
        last_shot_count_ = shots;
    }

    // ---- 最高优先级：急停 / 复位 ----
    if (input.emergency_stop) {
        EmergencyStop();
        return;
    }
    if (input.reset) {
        ClearFault(now_ms);
        return;
    }

    // ---- 故障聚合：任一子机构报错，整机进 Fault ----
    if (state_ != State::Fault) {
        if (Fric_.HasFault() || Ramm_.GetState() == ramm::Ramm_C::State::Fault) {
            Enter(State::Fault, now_ms);
        }
    }

    if (state_ == State::Fault) {
        Fric_.SetSpeed(0.0f);
        Ramm_.SetFiring(false);
        single_pending_ = false;
        last_mode_ = mode;
        return;
    }

    // 单发：进入 Single 的那个边沿记一发
    if (mode == FireMode::Single && last_mode_ != FireMode::Single) {
        single_pending_ = true;
    }
    last_mode_ = mode;

    switch (state_) {
        case State::Disabled:
            Fric_.SetSpeed(0.0f);
            Ramm_.SetFiring(false);
            single_pending_ = false;
            if (mode != FireMode::Safe) Enter(State::Spinup, now_ms);
            return;

        case State::Spinup:
            Fric_.SetSpeed(config_.Fire_Speed_);
            Ramm_.SetFiring(false);
            if (Fric_At_Speed()) {
                if (!ready_timing_) {
                    ready_timing_ = true;
                    ready_start_ms_ = now_ms;
                } else if (now_ms - ready_start_ms_ >= config_.Ready_Hold_MS_) {
                    Enter(State::Ready, now_ms);
                }
            } else {
                ready_timing_ = false;
            }
            if (state_ == State::Spinup &&
                now_ms - state_start_ms_ >= config_.Spinup_Timeout_MS_) {
                Enter(State::Fault, now_ms);   // 起不来：电机或轮子有问题
            }
            return;

        case State::Ready:
            Fric_.SetSpeed(config_.Fire_Speed_);
            if (!Fric_At_Speed()) {            // 打滑/掉速：退回重判
                Enter(State::Spinup, now_ms);
                return;
            }
            if (mode == FireMode::Safe) {
                Enter(State::Cooldown, now_ms);
                return;
            }
            if (mode == FireMode::Single) {
                Ramm_.SetFiring(false);
                if (single_pending_ && Burst_Allows(now_ms)) {
                    Ramm_.FireOnce();
                    single_pending_ = false;
                }
            } else if (mode == FireMode::Auto) {
                Ramm_.SetFiring(Burst_Allows(now_ms));
            } else {
                Ramm_.SetFiring(false);
            }
            return;

        case State::Cooldown:
            Fric_.SetSpeed(config_.Fire_Speed_);   // 保持转速，只是不发弹
            Ramm_.SetFiring(false);
            single_pending_ = false;
            if (mode != FireMode::Safe) {
                Enter(State::Ready, now_ms);
            } else if (now_ms - cooldown_start_ms_ >= config_.Cooldown_MS_) {
                Enter(State::Disabled, now_ms);
            }
            return;

        case State::Fault:
            return;
    }
}

bool Shoot::Fric_At_Speed() const {
    const float threshold = config_.Fire_Speed_ * config_.Ready_Ratio_;
    const float left = std::abs(Fric_.GetLeftFeedback().Speed);
    const float right = std::abs(Fric_.GetRightFeedback().Speed);
    return std::min(left, right) >= threshold;
}

bool Shoot::Burst_Allows(uint32_t now_ms) {
    if (config_.Burst_Shots_ == 0) return true;
    if (burst_window_start_ms_ == 0 ||
        now_ms - burst_window_start_ms_ >= config_.Burst_Window_MS_) {
        burst_window_start_ms_ = now_ms;
        burst_count_ = 0;
    }
    return burst_count_ < config_.Burst_Shots_;
}

void Shoot::Enter(State next, uint32_t now_ms) {
    if (state_ == next) return;
    state_ = next;
    state_start_ms_ = now_ms;
    ready_timing_ = false;

    switch (next) {
        case State::Disabled:
            Fric_.SetSpeed(0.0f);
            Ramm_.SetFiring(false);
            single_pending_ = false;
            break;
        case State::Cooldown:
            cooldown_start_ms_ = now_ms;
            Ramm_.SetFiring(false);
            break;
        case State::Fault:
            Fric_.SetSpeed(0.0f);
            Ramm_.SetFiring(false);
            single_pending_ = false;
            Ramm_.EmergencyStop();   // 拨弹盘硬停，避免顶弹
            break;
        default:
            break;
    }
}

void Shoot::EmergencyStop() {
    if (!initialized_) return;
    Fric_.SetSpeed(0.0f);
    Fric_.Enable(false);
    Ramm_.EmergencyStop();
    single_pending_ = false;
    state_ = State::Fault;
}

void Shoot::ClearFault(uint32_t now_ms) {
    Fric_.ClearFault();
    Fric_.Enable(true);
    Ramm_.ClearFault(now_ms);
    burst_count_ = 0;
    burst_window_start_ms_ = 0;
    single_pending_ = false;
    last_mode_ = FireMode::Safe;
    last_shot_count_ = Ramm_.GetShotCount();
    Enter(State::Disabled, now_ms);
}

bool Shoot::IsReady() const {
    return state_ == State::Ready && Fric_At_Speed();
}

}  // namespace shoot

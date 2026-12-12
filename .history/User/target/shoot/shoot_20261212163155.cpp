 #include "shoot.hpp"
#include "fric.hpp"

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
    left.spd_kp = 0.01f;
    left.spd_ki = 0.0001f;
    left.spd_kd = 0.0f;
    left.spd_i_limit = 0.0f;
    left.Max_Speed = 1000.0f;

    auto& right = config.fric_config.motor_right;
    right.motor_type = motor::MotorType_t::M3508;
    right.Control_Mode = motor::ControlMode::SPEED;
    right.fb_topic = "/fric_r/fb";
    right.cmd_topic = "/fric_r/torque_cmd";
    // 右摩擦轮速度环 PID。
    right.spd_kp = 0.01f;
    right.spd_ki = 0.0001f;
    right.spd_kd = 0.0f;
    right.spd_i_limit = 0.0f;
    right.Max_Speed = 1000.0f;

    auto& ramm = config.ramm_config.motor_config;
    ramm.motor_type = motor::MotorType_t::M2006;
    ramm.Control_Mode = motor::ControlMode::POSITION;
    ramm.fb_topic = "/ramm/fb";
    ramm.cmd_topic = "/ramm/torque_cmd";
    // 拨弹盘位置环 PID。
    ramm.pos_kp = 0.001f;
    ramm.pos_ki = 0.0f;
    ramm.pos_kd = 0.0f;
    ramm.pos_i_limit = 0.0f;
    // 拨弹盘速度环 PID。
    ramm.spd_kp = 0.001f;
    ramm.spd_ki = 0.0f;
    ramm.spd_kd = 0.0f;
    ramm.spd_i_limit = 0.0f;
    ramm.Max_Speed = 100.0f;
    ramm.wrap_angle = false;

    config.fric_config.Max_Target_Speed_ = 600.0f;
    config.ramm_config.Shot_Tolerance_ = 0.05f;   // 2.9°，0.02 太紧，容易被齿隙卡住
    config.ramm_config.Shot_Timeout_MS_ = 800;    // 必须大于单步物理时间
    config.ramm_config.Unjam_MS_ = 500;
    config.ramm_config.Jam_Detect_MS_ = 150;
    config.ramm_config.Max_Jam_Retry_ = 2;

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
        state_start_ms_ = now_ms;
        last_shot_count_ = Ramm_.GetShotCount();
        initialized_ = true;
    }
    return true;
}

void Shoot::GetTargets(uint32_t now_ms) {
    Input input{};
    input.rc_online = Remote_.Update(now_ms);

    if (!Remote_.Update(now_ms)) {      // 掉线：关摩擦轮、停拨弹
        Fric_.Close();
        Ramm_.Ceasefire();
        return;
    }
    const auto& channels = Remote_.GetRemote();
    if (input.rc_online) {
        const auto& channels = Remote_.GetRemote();
        if (channels.s[1] == Module::Remote::DT7::UP) {
            Fric_.ON();
        }
        else {
            Fric_.Close();
        }

        if (Fric_.DetectState() == fric::State::ON && channels.ch[3] > 0.9){
            Ramm_.Fire();
        }
        else if (Fric_.DetectState() == fric::State::ON && channels.ch[3] < 0.9){
            Ramm_.Ceasefire();
        }
    }
}

void Shoot::Shoot_Loop(uint32_t now_ms) {
    GetTargets(now_ms);

    Fric_.Loop(now_ms);
    Ramm_.Loop(now_ms);

}

bool Shoot::Ready_To_Fire() const {     //摩擦轮达速，允许发射
    const float threshold = config_.Fire_Speed_ * config_.Ready_Ratio_;
    const float left = std::abs(Fric_.GetLeftFeedback().Speed);
    const float right = std::abs(Fric_.GetRightFeedback().Speed);
    return std::min(left, right) >= threshold;
}

void Shoot::ClearFault(uint32_t now_ms) {
    Fric_.ClearFault();
    Fric_.Enable();
    Ramm_.ClearFault(now_ms);
    last_shot_count_ = Ramm_.GetShotCount();
}

bool Shoot::IsReady() const {
    return Ready_To_Fire();
}

}  // namespace shoot

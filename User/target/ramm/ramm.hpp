#pragma once

#include <cstdint>

#include "motor.hpp"

namespace ramm {
    enum class State : uint8_t {
        Idle,
        ON,
        Stuck,
        Fault
    };   //预位，运行，卡弹（反转），故障

    enum class Mode : uint8_t {
        Single,
        Continous
    };

// 拨弹盘：位置式单发拨弹，带堵转检测与反转清卡。
// 每个弹位对应固定转角；连发由状态机在上一次到位后自动续发。
class Ramm_C {
public:
    struct Config_t {
        motor::Config_t motor_config;         // 必须是 POSITION + ENCODER

        float Rad_Per_Ball_ = 25.1327f;        // 每个弹位转角（rad），9槽，1:36减速比，送一颗弹丸转4圈
        float Polarity_ = 1.0f;              // 拨弹方向 +1 / -1
        float Shot_Tolerance_ = 0.02f;        // 到位判据（rad）
        uint16_t Shot_Timeout_MS_ = 300;      // 超时判堵
        float Jam_Torque_Ratio_ = 0.7f;       // 指令扭矩 / Max_Torque 超过该值视为顶住
        float Jam_Speed_ = 0.5f;              // 视为"不动"的转速阈值（rad/s）
        uint16_t Jam_Detect_MS_ = 120;        // 堵转判据需要持续的时间
        uint16_t Unjam_MS_ = 1000;             // 清卡最长耗时
        uint8_t Max_Jam_Retry_ = 3;           // 连续清卡失败次数上限

        float Fire_Rate_ = 10.0f;    //默认射频10Hz
    };

    explicit Ramm_C(const Config_t& config);

    bool Init(uint32_t now_ms);
    void Loop(uint32_t now_ms);        // 1 kHz 调用

    void SetFireOnce();                          // 请求一发（遥控边沿调用）
    void SetFireContinous();
    void Fire();
    void Ceasefire();
    void SetFiring(bool firing);              // true = 连发
    void EmergencyStop();                     // 立即断使能并锁存
    void SetFireRateHz(float hz);
    void ClearFault(uint32_t now_ms);

    bool IsReady() const;
    void MotorClear(uint32_t now_ms);
    State GetState() const { return State_; }
    uint32_t GetShotCount() const { return shot_count_; }
    const motor::Feedback_t& GetFeedback() const { return motor_.GetFeedback(); }
    float GetTargetAngle() const { return shot_target_; }     // 当前目标角（Idle 时是保持点）
    float GetTorqueCommand() const { return motor_.GetTorqueCommand(); }

private:
    void StartShot(uint32_t now_ms);
    void StartUnjam(uint32_t now_ms);
    bool IsJammed() const;

    Config_t config_;
    motor::Motor_C motor_;

    State State_ = State::Idle;
    Mode Mode_ = Mode::Continous;
    float shot_target_ = 0.0f;
    float unjam_target_ = 0.0f;
    uint32_t state_start_ms_ = 0;
    uint32_t last_shot_ms_ = 0;
    uint32_t shot_interval_ms_ = 40;   //发射间隔
    uint32_t idle_enter_ms_ = 0;
    uint8_t jam_retry_ = 0;
    uint32_t shot_count_ = 0;
    bool Firing_ = false;
    bool initialized_ = false;
};

}  // namespace ramm
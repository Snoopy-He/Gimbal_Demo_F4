#pragma once

#include <cstdint>

#include "motor.hpp"

namespace fric {
    enum class State_t : uint8_t {
        OFF,
        Ramp,
        ON,
        Fault
    };  //关摩擦轮，摩擦轮斜坡，摩擦轮达速，故障

// 摩擦轮：只有速度单环，两轮反向旋转。
// 目标转速单位为输出轴 rad/s；电机侧 rpm 与 rad/s 的换算见 kRpmToRadPerSec。
class Fric_C {
public:
    static constexpr float kRpmToRadPerSec = 0.10471976f;  // 2*pi/60

    struct Config_t {
        motor::Config_t motor_left;
        motor::Config_t motor_right;

        float Left_Polarity_ = 1.0f;           // 左轮转向，+1.0f 或 -1.0f
        float Right_Polarity_ = -1.0f;         // 右轮与左轮反向
        float Max_Target_Speed_ = 40.0f;  // 允许的最高转速，rad/s
        float Ramp_Rate_ = 600.0f;        // 目标变化率，rad/s^2
    };

    explicit Fric_C(const Config_t& config);
    bool Init(uint32_t now_ms);      // 两轮就绪并使能
    void Loop(uint32_t now_ms);      // 1 kHz 调用
    void SetSpeed(float speed_rad_per_s);// 目标转速（输出轴，非负）
    void Enable();
    void ClearFault();
    bool IsReady() const;
    void MotorClear(uint32_t now_ms);
    bool HasFault() const { return Fault_Latched_; }

    // 只读状态检测：不计发、不改目标、不改斜坡，纯查询，可在任意任务里调用
    State_t DetectState() const;
    void ON();
    void Close();

    float GetTargetSpeed() const { return Ramp_Target_; }
    float GetLeftTorqueCommand() const { return Left_.GetTorqueCommand(); }

    const motor::Feedback_t& GetLeftFeedback() const { return Left_.GetFeedback(); }
    const motor::Feedback_t& GetRightFeedback() const { return Right_.GetFeedback(); }

private:
    void UpdateRamp(uint32_t now_ms);

    Config_t Config_;
    motor::Motor_C Left_;
    motor::Motor_C Right_;

    float Desired_Speed_ = 0.0f;   // 外部给定
    float Ramp_Target_ = 0.0f;     // 斜坡后的实际目标
    uint32_t Last_Update_Ms_ = 0;
    bool Enabled_ = false;
    bool Initialized_ = false;
    bool Fault_Latched_ = false;
};

}  // namespace fric

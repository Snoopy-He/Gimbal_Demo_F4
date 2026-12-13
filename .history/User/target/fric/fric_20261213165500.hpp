#pragma once

#include <cstdint>

#include "motor.hpp"

namespace fric {
    enum class State : uint8_t {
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
    void MotorClear();
    bool HasFault() const { return fault_latched_; }

    // 只读状态检测：不计发、不改目标、不改斜坡，纯查询，可在任意任务里调用
    State DetectState() const;
    void ON();
    void Close();

    float GetTargetSpeed() const { return Ramp_Target_; }
    float GetLeftTorqueCommand() const { return left_.GetTorqueCommand(); }

    const motor::Feedback& GetLeftFeedback() const { return left_.GetFeedback(); }
    const motor::Feedback& GetRightFeedback() const { return right_.GetFeedback(); }

private:
    void UpdateRamp(uint32_t now_ms);

    Config_t config_;
    motor::Motor_C left_;
    motor::Motor_C right_;

    float Desired_Speed_ = 0.0f;   // 外部给定
    float Ramp_Target_ = 0.0f;     // 斜坡后的实际目标
    uint32_t last_update_ms_ = 0;
    bool ramp_active_ = false;     // 本轮启动的斜坡起点是否已用实际转速初始化
    bool enabled_ = false;
    bool initialized_ = false;
    bool fault_latched_ = false;
};

}  // namespace fric

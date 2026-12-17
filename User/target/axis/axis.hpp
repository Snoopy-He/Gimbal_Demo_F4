#pragma once

#include <cstdint>
#include "motor.hpp"

namespace axis {

struct Config_t {
    motor::Config_t motor_config;
    float Max_Target_Speed_ = 0.5f;
    float Min_Angle_ = -3.1415927f;
    float Max_Angle_ = 3.1415927f;
    float IMU_Polarity = 1.0f;
    float Remote_Polarity = 1.0f;
    float Control_Sensitivity = 0.01f;
};

struct IMU_Data_t{
    float Angle = 0.0f;
    float Speed = 0.0f;
};

enum class LimitState_t : uint8_t {Normal, UnderMin, OverMax};

class Axis_C {
public:
    explicit Axis_C(const Config_t& config);
    bool Axis_Init(uint32_t now_ms, const IMU_Data_t* imu_data);
    // normalized_input is in [-1, 1] and commands axis speed.
    void Axis_Loop(float normalized_input, uint32_t now_ms, IMU_Data_t* imu_data);
    float GetTargetAngle() const {return Target_Angle_;}
    const void ReceiveIMUFeedback(const IMU_Data_t* imu_data){
        if (imu_data == nullptr) return;
        IMU_Data_.Angle = imu_data->Angle * Config_.IMU_Polarity;
        IMU_Data_.Speed = imu_data->Speed * Config_.IMU_Polarity;
    }

    void SetProtect(bool value){
        Protect_ =  value;
    }

    bool IsReady() const;
    void MotorClear(uint32_t now_ms);
    void SetSpeedFeedforward(float speed);
    void SetTorqueFeedforward(float torque);
    const motor::Feedback_t& GetFeedback() const;
    float GetTorqueCommand() const;
    float GetPIDOutput() const { return Motor_.GetPIDOutput();}
    LimitState_t GetLimitState() const {return LimitState_;}
private:
    motor::Motor_C Motor_;
    static float Wrap2Pi(float angle);      // 归一化到 (-pi, pi]
    static float WrapPositive(float angle); // 归一化到 [0, 2*pi)，仅用于区间判断
    bool InRange(float angle_rad) const;
    float ClampToRing(float angle_rad);
    Config_t Config_;
    IMU_Data_t IMU_Data_;
    LimitState_t LimitState_ = LimitState_t::Normal;
    float Speed_Forward_ = 0.0f;
    float Torque_Forward_ = 0.0f;
    float Width_ = 0.0f;
    float Target_Angle_ = 0.0f;
    bool Unlimited_ = false;
    uint32_t Last_Update_Ms_ = 0;
    bool Enabled_Requested_ = false; 
    uint32_t Last_Enable_Request_Ms_ = 0;
    bool Initialized_ = false;
    bool Protect_ = false;
};

}  // namespace Axis

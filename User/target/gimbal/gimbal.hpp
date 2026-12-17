#pragma once

#include <cstdint>
#include <memory>

#include "Details/DT7/DT7.hpp"
#include "axis.hpp"
#include "remote.hpp"
#include "imu.hpp"

namespace gimbal {

// Keep this type in sync with the RemoteControl template in User/xrobot.yaml.
// Switch both to Module::Remote::ET08A::Remote when using the ET08A decoder.
using RemoteDecoder = Module::Remote::DT7::Remote;

class Gimbal_C {
public:
    bool Gimbal_Init(uint32_t now_ms);
    bool Gimbal_GetTargets(uint32_t now_ms);
    bool Gimbal_GetIMU(uint32_t now_ms);
    void Gimbal_Loop(uint32_t now_ms);
    bool Gimbal_SafetyCheck(uint32_t now_ms);

    const motor::Feedback_t* GetYawFeedback() const;
    const motor::Feedback_t* GetPitchFeedback() const;
    const imu::EulerAngles_t* GetEulerAngles() const;
    float GetYawTargetAngle() const;
    float GetYawCommandTorque() const;
    float GetPitchPIDOutput() const;
    float GetPitchCommandTorque() const;
    float GetRemoteYawInput() const;

private:
    std::unique_ptr<axis::Axis_C> Yaw_Axis_;
    std::unique_ptr<axis::Axis_C> Pitch_Axis_;
    remote::Remote_C<RemoteDecoder> Remote_{};
    imu::IMU_C IMU_{};
    float yaw_target_ = 0.0f;
    float pitch_target_ = 0.0f;
    axis::IMU_Data_t Yaw_IMU_{};
    axis::IMU_Data_t Pitch_IMU_{};
    float yaw_imu_ = 0.0f;
    float pitch_imu_ = 0.0f;
    uint32_t last_target_ms_ = 0;
    uint32_t target_timeout_ms_ = 100;
    bool target_received_ = false;
    bool imu_received_ = false;
    bool remote_online_ = false;
    bool initialized_ = false;
};

}  // namespace gimbal

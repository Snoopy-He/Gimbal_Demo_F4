#pragma once

#include <cstdint>
#include <memory>

#include "DMMotor.hpp"
#include "DJIMotor.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "pid.hpp"
#include "subscriber/queue.hpp"
#include "topic.hpp"

namespace motor {

enum class MotorType_t : uint8_t {    //枚举电机类型
    GM6020,
    M3508,
    M2006,
    DM_J4310,
    DM_J4340,
    DM_J8009,
    DM_J10010L
};

enum class ManufacturerType_t : uint8_t {     //枚举电机生产商类型
    DJI,
    DM
};

enum class Fault_t : uint8_t {     //枚举错误类型
    NONE,
    NO_FEEDBACK,
    FEEDBACK_TIMEOUT,
    OVERTEMP,
};

enum class ControlMode_t : uint8_t {    //枚举控制类型，位置串级控制或者速度单环
    POSITION,
    SPEED
};

enum class LoopSource_t : uint8_t {   //枚举闭环类型，电机内置编码器或者外置IMU
    ENCODER,
    IMU
};

struct Feedback_t {           //电机反馈数据结构体
    float Angle = 0.0f;
    float Speed = 0.0f;
    float Torque = 0.0f;
    uint8_t Temperature = 0;
    bool Temperature_Valid = false;
    bool Online = false;                //电机是否在线
    bool Enabled = false;               //反馈确认的使能状态
    uint8_t DM_Status = 0xff;            //达妙反馈状态码，0xff 表示尚无已知状态
};

struct External_Angle_Source_t{
    float Angle = 0.0f;
    float Speed = 0.0f;
};

struct Config_t {
    MotorType_t motor_type = MotorType_t::GM6020;
    ManufacturerType_t manufacturer_type = ManufacturerType_t::DJI;
    // Must match the DMMotor control_mode in User/xrobot.yaml.
    DMMotor::ControlMode dm_control_mode = DMMotor::ControlMode::MIT;
    const char* fb_topic = nullptr;
    const char* cmd_topic = nullptr;
    uint8_t queue_depth = 8;

    ControlMode_t Control_Mode = ControlMode_t::POSITION;

    float pos_kp = 0.0f;
    float pos_ki = 0.0f;
    float pos_kd = 0.0f;
    float pos_i_limit = 1.0f;
    float Max_Speed = 100.0f;

    float spd_kp = 0.0f;
    float spd_ki = 0.0f;
    float spd_kd = 0.0f;
    float spd_i_limit = 1.0f;

    float Max_Torque = 1.0f;
    float Max_Temperature = 80.0f;
    uint32_t Feedback_Timeout_MS = 100;
    bool wrap_angle = true;
    LoopSource_t angle_source = LoopSource_t::ENCODER;

    bool Enabled = false;
    bool dm_error = false;
    float Torque_Command = 0.0f;
    uint32_t Last_Feedback_Time = 0;
};

struct Motor_Data_t{
    float Current_Angle = 0.0f;
    float Current_Speed = 0.0f;
    float Torque_Command = 0.0f;
};

class Motor_C {
protected:
    float CalculateTorque(float target);

private:
    using ReceiveFn = void (Motor_C::*)(uint32_t);
    using PublishFn = void (Motor_C::*)(float);
    void BindTopics();
    void ReceiveFeedback(uint32_t now_ms);
    void UpdateFault(uint32_t now_ms);
    bool CheckFaultAndProtect(uint32_t now_ms);
    void CommandTorque(float torque_nm);
    void PublishTorque(float torque_nm);
    void ReceiveDJIFeedback(uint32_t now_ms);
    void ReceiveDMFeedback(uint32_t now_ms);
    void PublishDJITorque(float torque);
    void PublishDMTorque(float torque);
    void PublishDmMode(DMMotor::CommandKind kind);

public:
    explicit Motor_C(const Config_t& config);
    Motor_C(const Motor_C&) = delete;
    Motor_C& operator=(const Motor_C&) = delete;
    virtual ~Motor_C() = default;

    void Motor_Loop(float target, uint32_t now_ms);
    void Enable();
    void ClearFault();
    bool RefreshFeedback(uint32_t now_ms);
    void Clear(uint32_t now_ms);

    const Feedback_t& GetFeedback() const {
        return feedback_;
    }

    Fault_t GetFault() const {
        return fault_;
    }

    bool IsReady() const {
        return feedback_.Online && fault_ == Fault_t::NONE;
    }

    bool IsFeedbackEnabled() const { return feedback_.Enabled; }
    bool IsDmOneToFour() const {
        return config_.manufacturer_type == ManufacturerType_t::DM &&
               config_.dm_control_mode == DMMotor::ControlMode::ONE_TO_FOUR;
    }

    void SetExternalAngle(float angle){   //设置外部角度源（IMU）
        External_Source_.Angle = angle;
    }

    void SetExternalSpeed(float speed){    //设置外部角速度源（IMU）
        External_Source_.Speed = speed; 
    }

    void SetSpeedFeedforward(float speed){
        Speed_Feedforward_ = speed;
    }

    void SetTorqueFeedforward(float torque){
        Torque_Feedforward_ = torque;
    }

    float SetCurrentAngle() const {
        if (config_.angle_source == LoopSource_t::IMU) {
            return External_Source_.Angle;
        }
        return feedback_.Angle;
    }

    float SetCurrentSpeed() const {
        if (config_.angle_source == LoopSource_t::IMU) {
            return External_Source_.Speed;
        }
        return feedback_.Speed;
    }

    float GetTorqueCommand() const {
        return config_.Torque_Command;
    }

    // Speed PID output after the PID's own output limit, before command protection.
    float GetPIDOutput() const { return pid_.SpdConfig.PID_Out; }

    float GetMaxTorque() const {
        return config_.Max_Torque;
    }

    static ManufacturerType_t ManufacturerTypeSet(MotorType_t type);

private:
    Config_t config_;
    LibXR::Topic command_topic_;
    std::unique_ptr<LibXR::SPSCQueue<DJIMotor::SolvedFeedback>> dji_queue_;
    std::unique_ptr<LibXR::Topic::QueuedSubscriber> dji_subscriber_;
    std::unique_ptr<LibXR::SPSCQueue<DMMotor::SolvedFeedback>> dm_queue_;
    std::unique_ptr<LibXR::Topic::QueuedSubscriber> dm_subscriber_;

    pid::PID_C pid_;
    Feedback_t feedback_{};
    Fault_t fault_ = Fault_t::NO_FEEDBACK;
    Motor_Data_t Motor_Data_{};
    External_Angle_Source_t External_Source_{};
    float Speed_Feedforward_ = 0.0f;
    float Torque_Feedforward_ = 0.0f;

    ReceiveFn receive_fn_ = nullptr;
    PublishFn publish_fn_ = nullptr;

};

}  // namespace motor




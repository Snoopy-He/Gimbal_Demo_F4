#include "motor.hpp"
#include <algorithm>
#include <cmath>

namespace motor {
namespace {
constexpr float kControlPeriodMs = 1.0f;
}
ManufacturerType_t Motor_C::ManufacturerTypeSet(MotorType_t type) {
    switch (type) {
        case MotorType_t::GM6020:
        case MotorType_t::M3508:
        case MotorType_t::M2006:
            return ManufacturerType_t::DJI;
        case MotorType_t::DM_J4310:
        case MotorType_t::DM_J4340:
        case MotorType_t::DM_J8009:
        case MotorType_t::DM_J10010L:
            return ManufacturerType_t::DM;
    }
    ASSERT(false);
    return ManufacturerType_t::DJI;
}

Motor_C::Motor_C(const Config_t& config) : config_(config) {     //构造函数
    ASSERT(config_.fb_topic != nullptr);   //断言反馈主题不为空，有问题则无法通过编译
    ASSERT(config_.cmd_topic != nullptr);
    ASSERT(config_.queue_depth >= 2);
    ASSERT(config_.Max_Speed > 0.0f);
    ASSERT(config_.Max_Torque > 0.0f);
    ASSERT(config_.Max_Temperature > 0.0f);
    config_.manufacturer_type = ManufacturerTypeSet(config_.motor_type);

    // 初始化PID参数，速度环和位置环
    pid_.SetConfig(&pid_.PosConfig, config_.pos_kp, config_.pos_ki, config_.pos_kd);
    pid_.SetSampleTime(&pid_.PosConfig, kControlPeriodMs);
    pid_.PosConfig.PID_ErrAllMax = config_.pos_i_limit;
    pid_.PosConfig.PID_OutMax = config_.Max_Speed;

    pid_.SetConfig(&pid_.SpdConfig, config_.spd_kp, config_.spd_ki, config_.spd_kd);
    pid_.SetSampleTime(&pid_.SpdConfig, kControlPeriodMs);
    pid_.SpdConfig.PID_ErrAllMax = config_.spd_i_limit;
    pid_.SpdConfig.PID_OutMax = config_.Max_Torque;
    BindTopics();
    ASSERT(receive_fn_ != nullptr && publish_fn_ != nullptr);
}

/*
根据电机类型绑定不同的主题和队列，DJI电机使用float类型的命令，而DM电机使用DMMotor::ControlCommand类型的命令。
*/
void Motor_C::BindTopics() {    
    if (config_.manufacturer_type == ManufacturerType_t::DJI) {
        command_topic_ = LibXR::Topic::CreateTopic<float>(config_.cmd_topic);
        dji_queue_ =
            std::make_unique<LibXR::SPSCQueue<DJIMotor::SolvedFeedback>>(
                config_.queue_depth);
        dji_subscriber_ =
            std::make_unique<LibXR::Topic::QueuedSubscriber>(
                config_.fb_topic,
                *dji_queue_);
        receive_fn_ = &Motor_C::ReceiveDJIFeedback;
        publish_fn_ = &Motor_C::PublishDJITorque;
        return;
    }

    command_topic_ = LibXR::Topic::CreateTopic<DMMotor::ControlCommand>(config_.cmd_topic);
    dm_queue_ = std::make_unique<LibXR::SPSCQueue<DMMotor::SolvedFeedback>>(config_.queue_depth);
    dm_subscriber_ = std::make_unique<LibXR::Topic::QueuedSubscriber>(config_.fb_topic,*dm_queue_);
    receive_fn_ = &Motor_C::ReceiveDMFeedback;
    publish_fn_ = &Motor_C::PublishDMTorque;
}

void Motor_C::ReceiveDJIFeedback(uint32_t now_ms) {
    DJIMotor::SolvedFeedback item{};
    while (dji_queue_->Pop(item) == LibXR::ErrorCode::OK) {
        feedback_.Angle = item.position_rad;
        feedback_.Speed = item.velocity_rad_per_sec;
        feedback_.Torque = item.torque_nm;
        feedback_.Temperature = item.temperature_c;
        feedback_.Temperature_Valid = item.temperature_valid;
        feedback_.Online = true;
        feedback_.Enabled = true;
        config_.Last_Feedback_Time = now_ms;
    }
}

void Motor_C::ReceiveDMFeedback(uint32_t now_ms) {
    DMMotor::SolvedFeedback item{};
    while (dm_queue_->Pop(item) == LibXR::ErrorCode::OK) {
        feedback_.Angle = item.position_rad;
        feedback_.Speed = item.velocity_rad_per_sec;
        feedback_.Torque = item.torque_nm;
        feedback_.Online = item.status_valid;
        feedback_.Enabled = item.status_valid && item.enabled;
        feedback_.DM_Status = static_cast<uint8_t>(item.status);
        feedback_.Temperature_Valid = item.mos_temperature_valid || item.rotor_temperature_valid;

        if (item.mos_temperature_valid && item.rotor_temperature_valid) {
            feedback_.Temperature = std::max(item.mos_temperature_c, item.rotor_temperature_c);
        } else if (item.mos_temperature_valid) {
            feedback_.Temperature = item.mos_temperature_c;
        } else if (item.rotor_temperature_valid) {
            feedback_.Temperature = item.rotor_temperature_c;
        }

        config_.dm_error = item.status != DMMotor::Status::ENABLED && item.status != DMMotor::Status::DISABLED;
        config_.Last_Feedback_Time = now_ms;
    }
}

void Motor_C::PublishDJITorque(float torque) {
    command_topic_.Publish(torque);
}

void Motor_C::PublishDMTorque(float torque) {
    DMMotor::ControlCommand command{};
    command.kind = DMMotor::CommandKind::CONTROL;
    command.torque_nm = torque;
    command_topic_.Publish(command);
}

void Motor_C::PublishDmMode(DMMotor::CommandKind kind) {
    if (config_.manufacturer_type != ManufacturerType_t::DM || IsDmOneToFour()) {
        return;
    }
    DMMotor::ControlCommand command{};
    command.kind = kind;
    command_topic_.Publish(command);
}

void Motor_C::ReceiveFeedback(uint32_t now_ms) {      
    (this->*receive_fn_)(now_ms);
}

void Motor_C::UpdateFault(uint32_t now_ms) {
    if (now_ms - config_.Last_Feedback_Time > config_.Feedback_Timeout_MS) {
        fault_ = Fault_t::FEEDBACK_TIMEOUT;
        feedback_.Online = false;
    } else if (feedback_.Temperature_Valid && feedback_.Temperature > config_.Max_Temperature) {
        fault_ = Fault_t::OVERTEMP;
    } else {
        fault_ = Fault_t::NONE;
    }
}

bool Motor_C::RefreshFeedback(uint32_t now_ms) {
    ReceiveFeedback(now_ms);
    UpdateFault(now_ms);

    if (fault_ != Fault_t::NONE) {
        return false;
    }

    return IsReady();
}

bool Motor_C::CheckFaultAndProtect(uint32_t now_ms) {
    const bool ready = RefreshFeedback(now_ms);

    if (config_.Enabled && ready) {
        return false;
    }

    pid_.ResetAll();
    config_.Torque_Command = 0.0f;
    if (config_.manufacturer_type == ManufacturerType_t::DJI || config_.Enabled) {
        PublishTorque(config_.Torque_Command);
    }
    return true;
}

void Motor_C::Motor_Loop(float target, uint32_t now_ms) {
    if (CheckFaultAndProtect(now_ms)) {
        return;
    }

    if (config_.Control_Mode == ControlMode_t::POSITION && config_.wrap_angle) {    //处理最短路径
        const float angle_feedback = SetCurrentAngle();
        target = angle_feedback + std::remainder(target - angle_feedback, static_cast<float>(LibXR::TWO_PI));
    }

    CommandTorque(CalculateTorque(target));
}

float Motor_C::CalculateTorque(float target) {
    if (config_.Control_Mode == ControlMode_t::SPEED) {
        return pid_.SingleLoop(&pid_.SpdConfig,Speed_Feedforward_ + SetCurrentSpeed(),target);
    }

    return Torque_Feedforward_ + pid_.Double_Pos_Spd(&pid_.SpdConfig,&pid_.PosConfig,SetCurrentAngle(),target,SetCurrentSpeed());
}

void Motor_C::CommandTorque(float torque_nm) {
    if (!std::isfinite(torque_nm) || !config_.Enabled || !feedback_.Online || fault_ != Fault_t::NONE) {
        torque_nm = 0.0f;
    }

    config_.Torque_Command = std::clamp(torque_nm, -config_.Max_Torque, config_.Max_Torque);
    PublishTorque(config_.Torque_Command);
}

void Motor_C::PublishTorque(float torque_nm) {
    (this->*publish_fn_)(torque_nm);
}

void Motor_C::Enable() {
    config_.Enabled = true;
    pid_.ResetAll();
    config_.Torque_Command = 0.0f;

    if (IsDmOneToFour()) {
        // This protocol has no MIT mode frames. Software enable/disable starts
        // with zero current; normal Motor_Loop supplies subsequent commands.
        PublishTorque(0.0f);
        return;
    }

    if (!config_.Enabled) {
        PublishTorque(0.0f);
        PublishDmMode(DMMotor::CommandKind::DISABLE);
        return;
    }

    PublishDmMode(DMMotor::CommandKind::ENABLE);
}

void Motor_C::ClearFault() {
    fault_ = Fault_t::NO_FEEDBACK;
    config_.dm_error = false;
    pid_.ResetAll();
    config_.Torque_Command = 0.0f;
    PublishTorque(0.0f);
    PublishDmMode(DMMotor::CommandKind::CLEAR_ERROR);
}

void Motor_C::Clear(uint32_t now_ms){
    RefreshFeedback(now_ms);
    pid_.ResetAll();
    config_.Torque_Command = 0.0f;
    PublishTorque(0.0f);
}

}  // namespace motor

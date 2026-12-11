#include "DJIMotor.hpp"

constexpr DJIMotor::ModelSpec GM6020_SPEC{
    .type = DJIMotor::MotorType::GM6020,
    .stock_ratio = 1.0f,
    .torque_constant = 0.741f,
    .current_scale = 3.0f / 16384.0f,
    .max_command = 16384,
    .receive_id_base = 0x204,
    .first_send_id = 0x1FE,
    .second_send_id = 0x2FE,
    .maximum_id = 7,
    .has_temperature = true,
};

constexpr DJIMotor::ModelSpec M3508_SPEC{
    .type = DJIMotor::MotorType::M3508,
    .stock_ratio = 3591.0f / 187.0f,
    .torque_constant = 0.3f,
    .current_scale = 20.0f / 16384.0f,
    .max_command = 16384,
    .receive_id_base = 0x200,
    .first_send_id = 0x200,
    .second_send_id = 0x1FF,
    .maximum_id = 8,
    .has_temperature = true,
};

constexpr DJIMotor::ModelSpec M2006_SPEC{
    .type = DJIMotor::MotorType::M2006,
    .stock_ratio = 36.0f,
    .torque_constant = 0.18f,
    .current_scale = 10.0f / 10000.0f,
    .max_command = 10000,
    .receive_id_base = 0x200,
    .first_send_id = 0x200,
    .second_send_id = 0x1FF,
    .maximum_id = 8,
    .has_temperature = false,
};

const DJIMotor::ModelSpec& DJIMotor::GetModelSpec(MotorType type)
{
  switch (type)
  {
    case MotorType::GM6020:
      return GM6020_SPEC;
    case MotorType::M3508:
      return M3508_SPEC;
    case MotorType::M2006:
      return M2006_SPEC;
  }
  return GM6020_SPEC;
}

namespace DJIWire
{
struct Command { std::int16_t current; };
struct Feedback
{
  std::uint16_t position;
  std::int16_t rpm, current;
  std::uint8_t temperature, reserved;
};
static_assert(wire::EncodedSize<Command> == 2);
static_assert(wire::EncodedSize<Feedback> == 8);
} // namespace DJIWire

Module::CanManager::TxSpec DJIMotor::MakeTxSpec(uint16_t id, MotorType type,
                                                uint32_t command_timeout_ms)
{
  const ModelSpec& spec = GetModelSpec(type);
  REQUIRE(id >= 1 && id <= spec.maximum_id);
  REQUIRE(command_timeout_ms > 0);

  // 每台电机在共享帧里占 2 字节；id 1..4 走第一条帧，5.. 走第二条
  const uint16_t send_id = (id <= 4) ? spec.first_send_id : spec.second_send_id;
  const std::size_t slot_index = static_cast<std::size_t>((id - 1) % 4);

  return Module::CanManager::TxSpec{
      .id = send_id,
      .type = LibXR::CAN::Type::STANDARD,
      .offset = slot_index * wire::EncodedSize<DJIWire::Command>,
      .length = wire::EncodedSize<DJIWire::Command>,
      .endian = wire::Endian::Big,
      .timeout_ms = command_timeout_ms,
      // 电调只认 8 字节的控制帧。不声明的话，挂两台电机的帧会以 DLC=4 发出去
      .min_frame_length = COMMAND_FRAME_LENGTH};
}

DJIMotor::DJIMotor(uint16_t id, MotorType type, float actual_total_ratio,
                   float init_pos_degree, const char* topic_name,
                   const char* torque_topic_name, uint32_t command_timeout_ms)
    : Module::CanManager::CanBusDevice(MakeTxSpec(id, type, command_timeout_ms)),
      model_spec_(GetModelSpec(type)),
      motor_id_(id),
      recv_id_(static_cast<uint16_t>(GetModelSpec(type).receive_id_base + id)),
      actual_total_ratio_(actual_total_ratio),
      current_to_torque_(0.0f),
      torque_to_raw_(0.0f),
      initial_position_rad_(0.0f),
      last_position_(0),
      position_circle_count_(0),
      is_first_feedback_(true),
      feedback_topic_(CreateFeedbackTopic(topic_name)),
      torque_command_topic_(CreateTorqueCommandTopic(torque_topic_name)),
      torque_command_callback_(
          LibXR::Topic::Callback::Create(&DJIMotor::OnTorqueCommand, this)),
      last_feedback_ms_(0),
      feedback_received_(false),
      invalid_command_count_(0),
      invalid_frame_count_(0),
      created_ms_(CurrentMilliseconds()),
      feedback_timeout_reported_(false),
      reported_invalid_command_count_(0),
      reported_invalid_frame_count_(0)
{
  // CAN 外设由 CanManager 持有，本模块只声明发送/接收契约，不直接碰硬件

  REQUIRE(std::isfinite(actual_total_ratio) && actual_total_ratio > 0.0f);
  REQUIRE(std::isfinite(init_pos_degree));

  // 力矩常数给在自带减速箱输出端，只有外加的那一级减速比需要额外折算
  const float additional_ratio = actual_total_ratio / model_spec_.stock_ratio;
  current_to_torque_ =
      model_spec_.current_scale * model_spec_.torque_constant * additional_ratio;
  REQUIRE(current_to_torque_ > 0.0f);
  torque_to_raw_ = 1.0f / current_to_torque_;
  initial_position_rad_ = init_pos_degree * std::numbers::pi_v<float> / 180.0f;

  torque_command_topic_.RegisterCallback(torque_command_callback_);
}

void DJIMotor::OnTorqueCommand(bool in_isr, DJIMotor* self, float torque_nm)
{
  UNUSED(in_isr);
  static_cast<void>(self->SetTorque(torque_nm));
}

std::optional<Module::CanManager::FilterConfig> DJIMotor::GetRxFilter() const
{
  return Module::CanManager::FilterConfig{.mode = LibXR::CAN::FilterMode::ID_RANGE,
                                          .start_id_mask = recv_id_,
                                          .end_id_mask = recv_id_,
                                          .type = LibXR::CAN::Type::STANDARD};
}

void DJIMotor::OnRxFrame(uint32_t id, LibXR::CAN::Type type, const std::byte* data,
                         std::size_t len)
{
  UNUSED(type);

  if (id != recv_id_)
  {
    return;
  }
  if (len < FEEDBACK_LENGTH)
  {
    invalid_frame_count_.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  DJIWire::Feedback raw{};
  if (!wire::Decode(std::span(data, FEEDBACK_LENGTH), raw, wire::Endian::Big))
  {
    invalid_frame_count_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  const auto [position, rpm, current, temperature, reserved] = raw;
  UNUSED(reserved);

  // 单圈计数展开：跨越半圈的跳变判为一次回绕
  if (is_first_feedback_)
  {
    last_position_ = position;
    is_first_feedback_ = false;
  }
  else
  {
    const int32_t delta =
        static_cast<int32_t>(position) - static_cast<int32_t>(last_position_);
    if (delta > COUNTS_PER_REVOLUTION / 2)
    {
      --position_circle_count_;
    }
    else if (delta < -COUNTS_PER_REVOLUTION / 2)
    {
      ++position_circle_count_;
    }
    last_position_ = position;
  }

  const int64_t unwrapped = position_circle_count_ * COUNTS_PER_REVOLUTION + position;

  SolvedFeedback feedback;
  feedback.position_rad =
      initial_position_rad_ +
      static_cast<float>(unwrapped) *
          (2.0f * std::numbers::pi_v<float> / static_cast<float>(COUNTS_PER_REVOLUTION)) /
          actual_total_ratio_;
  feedback.velocity_rad_per_sec = static_cast<float>(rpm) *
                                  (2.0f * std::numbers::pi_v<float> / 60.0f) /
                                  actual_total_ratio_;
  feedback.torque_nm = static_cast<float>(current) * current_to_torque_;
  feedback.temperature_c = temperature;
  feedback.temperature_valid = model_spec_.has_temperature;

  last_feedback_ms_.store(CurrentMilliseconds(), std::memory_order_release);
  feedback_received_.store(true, std::memory_order_release);
  feedback_topic_.PublishFromCallback(feedback, true);
}

LibXR::ErrorCode DJIMotor::SetRawCommand(int16_t command)
{
  if (command < -model_spec_.max_command || command > model_spec_.max_command)
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::OUT_OF_RANGE;
  }

  return WriteCommandToSlot(DJIWire::Command{command});
}

LibXR::ErrorCode DJIMotor::SetTorque(float torque_nm)
{
  if (!std::isfinite(torque_nm))
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::ARG_ERR;
  }

  // 力矩请求按量程饱和是刻意的：物理上要不到的力矩给到最大即可，不该整帧不发。
  // `SetRawCommand` 的越界检查因此只对直接写原始值的调用者生效。
  const float limit = static_cast<float>(model_spec_.max_command);
  const float raw = std::clamp(torque_nm * torque_to_raw_, -limit, limit);

  return SetRawCommand(static_cast<int16_t>(raw));
}

void DJIMotor::OnMonitor()
{
  const uint32_t now = CurrentMilliseconds();
  const bool received = feedback_received_.load(std::memory_order_acquire);

  // 无效命令与坏帧计数只在变化时上报，避免每个周期刷屏
  const uint32_t invalid_commands =
      invalid_command_count_.load(std::memory_order_relaxed);
  const uint32_t invalid_frames = invalid_frame_count_.load(std::memory_order_relaxed);
  if (invalid_commands != reported_invalid_command_count_ ||
      invalid_frames != reported_invalid_frame_count_)
  {
    LibXR::STDIO::Printf<"DJIMotor[%u]: rejected commands=%u, malformed frames=%u\n">(
        static_cast<unsigned>(motor_id_), static_cast<unsigned>(invalid_commands),
        static_cast<unsigned>(invalid_frames));
    reported_invalid_command_count_ = invalid_commands;
    reported_invalid_frame_count_ = invalid_frames;
  }

  if (!received)
  {
    if (now - created_ms_ > FEEDBACK_TIMEOUT_MS && !feedback_timeout_reported_)
    {
      LibXR::STDIO::Printf<"DJIMotor[%u]: feedback never received\n">(
          static_cast<unsigned>(motor_id_));
      feedback_timeout_reported_ = true;
    }
    return;
  }

  const uint32_t last_feedback = last_feedback_ms_.load(std::memory_order_acquire);

  if (now - last_feedback > FEEDBACK_TIMEOUT_MS)
  {
    if (!feedback_timeout_reported_)
    {
      LibXR::STDIO::Printf<"DJIMotor[%u]: feedback timeout\n">(
          static_cast<unsigned>(motor_id_));
      feedback_timeout_reported_ = true;
    }
  }
  else if (feedback_timeout_reported_)
  {
    LibXR::STDIO::Printf<"DJIMotor[%u]: feedback recovered\n">(
        static_cast<unsigned>(motor_id_));
    feedback_timeout_reported_ = false;
  }
}

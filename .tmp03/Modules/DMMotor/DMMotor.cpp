#include "DMMotor.hpp"

constexpr DMMotor::ModelSpec J4310_SPEC{
    .type = DMMotor::MotorType::DM_J4310_2EC,
    .stock_ratio = 10.0f,
    .torque_per_amp = 0.714286f,
};

constexpr DMMotor::ModelSpec J4340_SPEC{
    .type = DMMotor::MotorType::DM_J4340_2EC,
    .stock_ratio = 40.0f,
    .torque_per_amp = 3.0f,
};

constexpr DMMotor::ModelSpec J8009_SPEC{
    .type = DMMotor::MotorType::DM_J8009_2EC,
    .stock_ratio = 9.0f,
    .torque_per_amp = 1.0f,
};

constexpr DMMotor::ModelSpec J10010L_SPEC{
  .type = DMMotor::MotorType::DM_J10010L_2EC,
  .stock_ratio = 10.0f,
  .torque_per_amp = 0.0f,
};

const DMMotor::ModelSpec& DMMotor::GetModelSpec(MotorType type)
{
  switch (type)
  {
    case MotorType::DM_J4310_2EC:
      return J4310_SPEC;
    case MotorType::DM_J4340_2EC:
      return J4340_SPEC;
    case MotorType::DM_J8009_2EC:
      return J8009_SPEC;
    case MotorType::DM_J10010L_2EC:
      return J10010L_SPEC;
  }
  return J4310_SPEC;
}

DMMotor::Status DMMotor::DecodeStatus(uint8_t raw)
{
  switch (raw)
  {
    case 0x0:
      return Status::DISABLED;
    case 0x1:
      return Status::ENABLED;
    case 0x3:
      return Status::OUTPUT_CALIBRATION_ANOMALY;
    case 0x4:
      return Status::SENSOR_OUTPUT_ANOMALY;
    case 0x8:
      return Status::OVERVOLTAGE;
    case 0x9:
      return Status::UNDERVOLTAGE;
    case 0xA:
      return Status::OVERCURRENT;
    case 0xB:
      return Status::MOS_OVERTEMPERATURE;
    case 0xC:
      return Status::COIL_OVERTEMPERATURE;
    case 0xD:
      return Status::COMMUNICATION_LOST;
    case 0xE:
      return Status::OVERLOAD;
    default:
      return Status::UNKNOWN;
  }
}

// ---- 命令报文 / Command frames ----

/// MIT 控制帧：位置 16 位 + 速度 12 位 + Kp 12 位 + Kd 12 位 + 力矩 12 位，正好 8 字节
/// MIT control frame: 16-bit position + 12-bit velocity/Kp/Kd/torque packed into 8 bytes
///
/// 这是一段固定的位域打包，与 `TxSpec.endian` 无关；字节序参数只为满足
/// CanManager 的 `Serializable` 契约而保留。
struct DMMitCommand
{
  uint16_t position_uint;
  uint16_t velocity_uint;
  uint16_t kp_uint;
  uint16_t kd_uint;
  uint16_t torque_uint;

  std::size_t Serialize(std::byte* buffer, Module::CanManager::DataEndian endian) const
  {
    UNUSED(endian);
    buffer[0] = static_cast<std::byte>(position_uint >> 8);
    buffer[1] = static_cast<std::byte>(position_uint & 0xFF);
    buffer[2] = static_cast<std::byte>(velocity_uint >> 4);
    buffer[3] = static_cast<std::byte>(((velocity_uint & 0x0F) << 4) | (kp_uint >> 8));
    buffer[4] = static_cast<std::byte>(kp_uint & 0xFF);
    buffer[5] = static_cast<std::byte>(kd_uint >> 4);
    buffer[6] = static_cast<std::byte>(((kd_uint & 0x0F) << 4) | (torque_uint >> 8));
    buffer[7] = static_cast<std::byte>(torque_uint & 0xFF);
    return 8;
  }

  static DMMitCommand Deserialize(const std::byte* buffer,
                                  Module::CanManager::DataEndian endian)
  {
    UNUSED(endian);
    const auto byte_at = [buffer](std::size_t index)
    { return static_cast<uint16_t>(buffer[index]); };

    DMMitCommand command{};
    command.position_uint = static_cast<uint16_t>((byte_at(0) << 8) | byte_at(1));
    command.velocity_uint =
        static_cast<uint16_t>((byte_at(2) << 4) | ((byte_at(3) >> 4) & 0x0F));
    command.kp_uint = static_cast<uint16_t>(((byte_at(3) & 0x0F) << 8) | byte_at(4));
    command.kd_uint =
        static_cast<uint16_t>((byte_at(5) << 4) | ((byte_at(6) >> 4) & 0x0F));
    command.torque_uint = static_cast<uint16_t>(((byte_at(6) & 0x0F) << 8) | byte_at(7));
    return command;
  }

  static constexpr std::size_t GetSerializedSize() { return 8; }
};

static_assert(Module::CanManager::Serializable<DMMitCommand>);

/// 一拖四电流帧里属于本电机的 2 字节 / The 2 bytes this motor owns in the 1-to-4 frame
struct DMCurrentCommand
{
  int16_t current_raw;

  std::size_t Serialize(std::byte* buffer, Module::CanManager::DataEndian endian) const
  {
    const auto raw = static_cast<uint16_t>(current_raw);
    if (endian == Module::CanManager::DataEndian::BigEndian)
    {
      buffer[0] = static_cast<std::byte>(raw >> 8);
      buffer[1] = static_cast<std::byte>(raw & 0xFF);
    }
    else
    {
      buffer[0] = static_cast<std::byte>(raw & 0xFF);
      buffer[1] = static_cast<std::byte>(raw >> 8);
    }
    return 2;
  }

  static DMCurrentCommand Deserialize(const std::byte* buffer,
                                      Module::CanManager::DataEndian endian)
  {
    const auto low = static_cast<uint16_t>(buffer[0]);
    const auto high = static_cast<uint16_t>(buffer[1]);
    const uint16_t raw = (endian == Module::CanManager::DataEndian::BigEndian)
                             ? static_cast<uint16_t>((low << 8) | high)
                             : static_cast<uint16_t>(low | (high << 8));
    return DMCurrentCommand{static_cast<int16_t>(raw)};
  }

  static constexpr std::size_t GetSerializedSize() { return 2; }
};

static_assert(Module::CanManager::Serializable<DMCurrentCommand>);

/// 位置速度帧：位置 0.01°、速度 0.01°/s、力矩上限 0.01 Nm
/// Position-velocity frame: 0.01 deg, 0.01 deg/s, 0.01 Nm per LSB
struct DMPositionVelocityCommand
{
  float position_rad;
  float velocity_rad_per_sec;
  std::size_t Serialize(std::byte* buffer, Module::CanManager::DataEndian endian) const
  {
    using Module::CanManager::detail::SerializeField;
    SerializeField(buffer, std::bit_cast<uint32_t>(position_rad), endian);
    SerializeField(buffer + 4, std::bit_cast<uint32_t>(velocity_rad_per_sec), endian);
    return 8;
  }
  static DMPositionVelocityCommand Deserialize(const std::byte* buffer,
                                               Module::CanManager::DataEndian endian)
  {
    using Module::CanManager::detail::DeserializeField;
    return {std::bit_cast<float>(DeserializeField<uint32_t>(buffer, endian)),
            std::bit_cast<float>(DeserializeField<uint32_t>(buffer + 4, endian))};
  }
  static constexpr std::size_t GetSerializedSize() { return 8; }
};
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);

static_assert(Module::CanManager::Serializable<DMPositionVelocityCommand>);

/// 模式帧：前 7 字节 0xFF，末字节是动作码 / Mode frame: seven 0xFF bytes plus an action
/// code
///
/// 达妙手册规定 0xFC 使能、0xFD 失能、0xFB 清除错误。
struct DMModeCommand
{
  static constexpr uint8_t ENABLE_CODE = 0xFC;
  static constexpr uint8_t DISABLE_CODE = 0xFD;
  static constexpr uint8_t CLEAR_ERROR_CODE = 0xFB;

  uint8_t code;

  std::size_t Serialize(std::byte* buffer, Module::CanManager::DataEndian endian) const
  {
    UNUSED(endian);
    for (std::size_t index = 0; index < 7u; ++index)
    {
      buffer[index] = static_cast<std::byte>(0xFF);
    }
    buffer[7] = static_cast<std::byte>(code);
    return 8;
  }

  static DMModeCommand Deserialize(const std::byte* buffer,
                                   Module::CanManager::DataEndian endian)
  {
    UNUSED(endian);
    return DMModeCommand{static_cast<uint8_t>(buffer[7])};
  }

  static constexpr std::size_t GetSerializedSize() { return 8; }
};

static_assert(Module::CanManager::Serializable<DMModeCommand>);

// ---- 发送声明与构造 / Transmit declaration and construction ----

Module::CanManager::TxSpec DMMotor::MakeTxSpec(uint16_t motor_id, uint16_t feedback_id,
                                               ControlMode control_mode,
                                               uint32_t command_timeout_ms)
{
  REQUIRE(command_timeout_ms > 0);

  if (control_mode == ControlMode::MIT)
  {
    // MIT 模式的发送标识是 0x000 + CAN ID，反馈走电机侧独立配置的主机 ID
    REQUIRE(motor_id >= 0 && motor_id <= MIT_MAX_MOTOR_ID);
    REQUIRE(feedback_id >= 0 && feedback_id <= 0x7FF);
    return Module::CanManager::TxSpec{
        .id = static_cast<uint32_t>(MIT_SEND_ID_BASE + motor_id),
        .type = LibXR::CAN::Type::STANDARD,
        .offset = 0,
        .length = DMMitCommand::GetSerializedSize(),
        // 位域打包与字节序无关，这里只是把契约填满
        .endian = Module::CanManager::DataEndian::BigEndian,
        .timeout_ms = command_timeout_ms,
        .min_frame_length = COMMAND_FRAME_LENGTH};
  }

  if (control_mode == ControlMode::ONE_TO_FOUR)
  {
    REQUIRE(motor_id >= 1 && motor_id <= 8);
    REQUIRE(feedback_id == ONE_TO_FOUR_FEEDBACK_BASE + motor_id);
    const uint16_t send_id =
        (motor_id <= 4) ? ONE_TO_FOUR_SEND_ID_LOW : ONE_TO_FOUR_SEND_ID_HIGH;
    const auto slot_index = static_cast<std::size_t>((motor_id - 1) % 4);
    return Module::CanManager::TxSpec {
        .id = send_id,
        .type = LibXR::CAN::Type::STANDARD,
        .offset = slot_index * DMCurrentCommand::GetSerializedSize(),
        .length = DMCurrentCommand::GetSerializedSize(),
        .endian = Module::CanManager::DataEndian::LittleEndian,
        .timeout_ms = command_timeout_ms,
        // 一拖四板卡只认 8 字节的控制帧；挂不满四台时靠这个撑住帧长
        .min_frame_length = COMMAND_FRAME_LENGTH
    };
  }

  // POSITION_VELOCITY：与 MIT 同属原生协议，发送标识是 0x100 + CAN ID，反馈同样走电机侧
  // 独立配置的主机 ID——它不由 CAN ID 推出，所以这里只校验它是个合法标准标识
  REQUIRE(control_mode == ControlMode::POSITION_VELOCITY);
  REQUIRE(motor_id <= POSITION_VELOCITY_MAX_MOTOR_ID);
  REQUIRE(feedback_id <= 0x7FF);
  return Module::CanManager::TxSpec{
      .id = static_cast<uint32_t>(POSITION_VELOCITY_ID_BASE + motor_id),
      .type = LibXR::CAN::Type::STANDARD,
      .offset = 0,
      .length = DMPositionVelocityCommand::GetSerializedSize(),
      .endian = Module::CanManager::DataEndian::LittleEndian,
      .timeout_ms = command_timeout_ms,
      .min_frame_length = COMMAND_FRAME_LENGTH};
}

LibXR::Topic DMMotor::CreateFeedbackTopic(const char* name)
{
  REQUIRE(name != nullptr);
  return LibXR::Topic::CreateTopic<SolvedFeedback>(name);
}

LibXR::Topic DMMotor::CreateCommandTopic(const char* name)
{
  REQUIRE(name != nullptr);
  return LibXR::Topic::CreateTopic<ControlCommand>(name);
}

uint32_t DMMotor::CurrentMilliseconds()
{
  return static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
}

DMMotor::DMMotor(LibXR::HardwareContainer& hw, LibXR::ApplicationManager& app,
                 uint16_t motor_id, uint16_t feedback_id, MotorType motor_type,
                 ControlMode control_mode, float actual_total_ratio,
                 float init_pos_degree, float p_max, float v_max, float t_max,
                 const char* feedback_topic_name, const char* command_topic_name,
                 uint32_t command_timeout_ms, float torque_per_amp)
    : Module::CanManager::CanBusDevice(
          MakeTxSpec(motor_id, feedback_id, control_mode, command_timeout_ms)),
      model_spec_(GetModelSpec(motor_type)),
      motor_id_(motor_id),
      feedback_id_(feedback_id),
      control_mode_(control_mode),
      additional_ratio_(0.0f),
      initial_position_rad_(0.0f),
      current_to_torque_(0.0f),
      p_max_(p_max),
      v_max_(v_max),
      t_max_(t_max),
      mit_position_(0.0f),
      mit_velocity_(0.0f),
      mit_kp_(0.0f),
      mit_kd_(0.0f),
      pending_mode_request_(ModeRequest::NONE),
      mode_request_ms_(0),
      desired_enabled_(false),
      last_one_to_four_position_(0),
      one_to_four_circle_count_(0),
      is_first_one_to_four_feedback_(true),
      last_torque_limit_nm_(0.0f),
      feedback_topic_(CreateFeedbackTopic(feedback_topic_name)),
      command_topic_(CreateCommandTopic(command_topic_name)),
      command_callback_(LibXR::Topic::Callback::Create(&DMMotor::OnCommandMessage, this)),
      last_position_rad_(0.0f),
      last_status_raw_(static_cast<uint8_t>(Status::UNKNOWN)),
      last_enabled_(false),
      last_feedback_ms_(0),
      feedback_received_(false),
      invalid_command_count_(0),
      invalid_frame_count_(0),
      created_ms_(CurrentMilliseconds()),
      feedback_timeout_reported_(false),
      enable_mismatch_reported_(false),
      reported_status_(Status::UNKNOWN),
      reported_invalid_command_count_(0),
      reported_invalid_frame_count_(0)
{
  // CAN 外设由 CanManager 持有，本模块只声明发送/接收契约，不直接碰硬件
  UNUSED(hw);

  REQUIRE(std::isfinite(actual_total_ratio) && actual_total_ratio > 0.0f);
  REQUIRE(std::isfinite(init_pos_degree));
  // MIT 的三个量程是编解码的分母，非正数会让压缩比失去意义
  REQUIRE(std::isfinite(p_max) && p_max > 0.0f);
  REQUIRE(std::isfinite(v_max) && v_max > 0.0f);
  REQUIRE(std::isfinite(t_max) && t_max > 0.0f);

  // 扭矩常数给在自带减速箱输出端，只有外加的那一级减速比需要额外折算
  if (torque_per_amp > 0.0f)
  {
    model_spec_.torque_per_amp = torque_per_amp;
  }

  additional_ratio_ = actual_total_ratio / model_spec_.stock_ratio;
  REQUIRE(std::isfinite(additional_ratio_) && additional_ratio_ > 0.0f);
  initial_position_rad_ = init_pos_degree * std::numbers::pi_v<float> / 180.0f;
  current_to_torque_ = model_spec_.torque_per_amp * additional_ratio_;

  command_topic_.RegisterCallback(command_callback_);
  app.Register(*this);
}

void DMMotor::OnCommandMessage(bool in_isr, DMMotor* self, const ControlCommand& command)
{
  UNUSED(in_isr);

  switch (command.kind)
  {
    case CommandKind::ENABLE:
      static_cast<void>(self->Enable());
      return;
    case CommandKind::DISABLE:
      static_cast<void>(self->Disable());
      return;
    case CommandKind::CLEAR_ERROR:
      static_cast<void>(self->ClearError());
      return;
    case CommandKind::CONTROL:
      break;
  }

  switch (self->control_mode_)
  {
    case ControlMode::MIT:
      static_cast<void>(self->SetMITCommand(command.position_rad,
                                            command.velocity_rad_per_sec, command.kp,
                                            command.kd, command.torque_nm));
      return;
    case ControlMode::ONE_TO_FOUR:
      static_cast<void>(self->SetTorque(command.torque_nm));
      return;
    case ControlMode::POSITION_VELOCITY:
      static_cast<void>(self->SetPositionVelocity(
          command.position_rad, command.velocity_rad_per_sec, command.torque_nm));
      return;
  }
}

// ---- 单位换算与压缩编码 / Unit conversion and compressed encoding ----

float DMMotor::OutputToMotorPosition(float output_rad) const
{
  return (output_rad - initial_position_rad_) * additional_ratio_;
}

float DMMotor::MotorToOutputPosition(float motor_rad) const
{
  return motor_rad / additional_ratio_ + initial_position_rad_;
}

float DMMotor::OutputToMotorVelocity(float output_rad_per_sec) const
{
  return output_rad_per_sec * additional_ratio_;
}

float DMMotor::MotorToOutputVelocity(float motor_rad_per_sec) const
{
  return motor_rad_per_sec / additional_ratio_;
}

float DMMotor::OutputToMotorTorque(float output_nm) const
{
  return output_nm / additional_ratio_;
}

float DMMotor::MotorToOutputTorque(float motor_nm) const
{
  return motor_nm * additional_ratio_;
}

/// 把一个物理量线性压缩到 `bits` 位无符号整数，超量程按量程饱和
/// Compress one physical value into an unsigned integer of `bits` bits, saturating
///
/// 与达妙/MIT 参考实现一致，最后一步是截断而不是四舍五入。
uint16_t DMMotor::FloatToUint(float value, float min, float max, uint8_t bits)
{
  const float span = max - min;
  const auto max_raw = static_cast<float>((1u << bits) - 1u);
  if (!std::isfinite(value) || !std::isfinite(span) || span <= 0.0f)
  {
    return 0;
  }
  const float ratio = (value - min) / span;
  return static_cast<uint16_t>(std::clamp(ratio * max_raw, 0.0f, max_raw));
}

float DMMotor::UintToFloat(uint32_t raw, float min, float max, uint8_t bits)
{
  const float span = max - min;
  const auto max_raw = static_cast<float>((1u << bits) - 1u);
  if (!std::isfinite(span) || span <= 0.0f)
  {
    return min;
  }
  return min + (static_cast<float>(raw) / max_raw) * span;
}

// ---- 控制命令 / Control commands ----

LibXR::ErrorCode DMMotor::SetMITCommand(float position_rad, float velocity_rad_per_sec,
                                        float kp, float kd, float torque_nm)
{
  if (control_mode_ != ControlMode::MIT)
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::NOT_SUPPORT;
  }
  if (!std::isfinite(position_rad) || !std::isfinite(velocity_rad_per_sec) ||
      !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(torque_nm))
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::ARG_ERR;
  }
  // 命令槽里还压着一帧模式报文，先让它发出去。这不是调用方的错误，不计入无效命令。
  if (IsModeFramePending())
  {
    return LibXR::ErrorCode::BUSY;
  }

  mit_position_.store(position_rad, std::memory_order_relaxed);
  mit_velocity_.store(velocity_rad_per_sec, std::memory_order_relaxed);
  mit_kp_.store(kp, std::memory_order_relaxed);
  mit_kd_.store(kd, std::memory_order_relaxed);

  const DMMitCommand command{
      .position_uint =
          FloatToUint(OutputToMotorPosition(position_rad), -p_max_, p_max_, 16),
      .velocity_uint =
          FloatToUint(OutputToMotorVelocity(velocity_rad_per_sec), -v_max_, v_max_, 12),
      // Kp/Kd 是电机内部阻抗律的增益，按电机侧单位原样透传
      .kp_uint = FloatToUint(kp, 0.0f, MIT_KP_MAX, 12),
      .kd_uint = FloatToUint(kd, 0.0f, MIT_KD_MAX, 12),
      .torque_uint = FloatToUint(OutputToMotorTorque(torque_nm), -t_max_, t_max_, 12)};

  return WriteCommandToSlot(command);
}

LibXR::ErrorCode DMMotor::SetRawCurrent(int16_t command)
{
  if (control_mode_ != ControlMode::ONE_TO_FOUR)
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::NOT_SUPPORT;
  }

  return WriteCommandToSlot(DMCurrentCommand{command});
}

LibXR::ErrorCode DMMotor::SetCurrent(float current_amp)
{
  if (control_mode_ != ControlMode::ONE_TO_FOUR)
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::NOT_SUPPORT;
  }
  if (!std::isfinite(current_amp))
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::ARG_ERR;
  }

  const float raw =
      std::clamp(std::round(current_amp * ONE_TO_FOUR_RAW_PER_AMP), -16384.f, 16384.f);
  return SetRawCurrent(static_cast<int16_t>(raw));
}

LibXR::ErrorCode DMMotor::SetTorque(float torque_nm)
{
  switch (control_mode_)
  {
    case ControlMode::MIT:
      // 位置、速度与增益沿用上一次的命令，只换前馈力矩
      return SetMITCommand(mit_position_.load(std::memory_order_relaxed),
                           mit_velocity_.load(std::memory_order_relaxed),
                           mit_kp_.load(std::memory_order_relaxed),
                           mit_kd_.load(std::memory_order_relaxed), torque_nm);
    case ControlMode::ONE_TO_FOUR:
      if (!std::isfinite(torque_nm))
      {
        invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
        return LibXR::ErrorCode::ARG_ERR;
      }
      return SetCurrent(torque_nm / current_to_torque_);
    case ControlMode::POSITION_VELOCITY:
      break;
  }

  // 位置速度模式里力矩只是一个上限，不能单独下发
  invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
  return LibXR::ErrorCode::NOT_SUPPORT;
}

LibXR::ErrorCode DMMotor::SetPositionVelocity(float position_rad,
                                              float velocity_rad_per_sec,
                                              float max_torque_nm)
{
  if (control_mode_ != ControlMode::POSITION_VELOCITY)
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::NOT_SUPPORT;
  }
  if (!std::isfinite(position_rad) || !std::isfinite(velocity_rad_per_sec) ||
      !std::isfinite(max_torque_nm) || max_torque_nm < 0.0f || velocity_rad_per_sec < 0.0f)
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::ARG_ERR;
  }
  if (IsModeFramePending()) { return LibXR::ErrorCode::BUSY; }
  const float position = OutputToMotorPosition(position_rad);
  const float speed = OutputToMotorVelocity(velocity_rad_per_sec);
  if (!std::isfinite(position) || !std::isfinite(speed) ||
      std::abs(position) > p_max_ || speed > v_max_)
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::OUT_OF_RANGE;
  }
  return WriteCommandToSlot(DMPositionVelocityCommand{position, speed});
}

// ---- 模式帧 / Mode frames ----

bool DMMotor::IsModeFramePending() const
{
  if (pending_mode_request_.load(std::memory_order_acquire) == ModeRequest::NONE)
  {
    return false;
  }
  // 没等到反馈确认也不能永远占着槽，超过保持窗口就放行控制命令。
  //
  // 保持窗口取命令超时：CanManager 在构造期要求 timeout_ms >= period_ms * 2，所以
  // 占住这么久至少有两个发送时机；而超过 timeout_ms 之后槽里的模式帧已经算过期、
  // CanManager 本来就不会再发它，继续占着槽只是白挡控制命令。两边的边界因此一致
  // （CanManager 以 age <= timeout_ms 判新鲜）。
  const uint32_t elapsed =
      CurrentMilliseconds() - mode_request_ms_.load(std::memory_order_relaxed);
  return elapsed <= GetTxTimeoutMs();
}

void DMMotor::ResolveModeRequest(Status status)
{
  bool resolved = false;
  switch (pending_mode_request_.load(std::memory_order_acquire))
  {
    case ModeRequest::NONE:
      return;
    case ModeRequest::ENABLE:
      resolved = (status == Status::ENABLED);
      break;
    case ModeRequest::DISABLE:
      resolved = (status == Status::DISABLED);
      break;
    case ModeRequest::CLEAR_ERROR:
      resolved = (status == Status::DISABLED || status == Status::ENABLED);
      break;
  }

  if (resolved)
  {
    pending_mode_request_.store(ModeRequest::NONE, std::memory_order_release);
  }
}

LibXR::ErrorCode DMMotor::WriteModeFrame(ModeRequest request)
{
  // 只有一拖四模式的报文里没有定义了使能/失能/清错帧。
  if (control_mode_ == ControlMode::ONE_TO_FOUR)
  {
    invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
    return LibXR::ErrorCode::NOT_SUPPORT;
  }

  uint8_t code = 0;
  switch (request)
  {
    case ModeRequest::ENABLE:
      code = DMModeCommand::ENABLE_CODE;
      break;
    case ModeRequest::DISABLE:
      code = DMModeCommand::DISABLE_CODE;
      break;
    case ModeRequest::CLEAR_ERROR:
      code = DMModeCommand::CLEAR_ERROR_CODE;
      break;
    case ModeRequest::NONE:
      return LibXR::ErrorCode::ARG_ERR;
  }

  // 命令槽只有一格：在前一帧模式报文发出去之前再写一帧会把它整帧覆盖掉，使能/清错
  // 就这么静默丢失。此时让调用方稍后重试，这不是它的错误，不计入无效命令。
  //
  // 失能是唯一的例外：停机不能被任何东西挡住，而"覆盖掉一帧待发的使能/清错、改成
  // 失能"恰好就是想要的结果。
  if (request != ModeRequest::DISABLE && IsModeFramePending())
  {
    return LibXR::ErrorCode::BUSY;
  }

  const LibXR::ErrorCode result = WriteCommandToSlot(DMModeCommand{code});
  if (result != LibXR::ErrorCode::OK)
  {
    return result;
  }

  // 先记时刻再落闩，`IsModeFramePending()` 读到闩上时时刻一定已经写好
  mode_request_ms_.store(CurrentMilliseconds(), std::memory_order_relaxed);
  pending_mode_request_.store(request, std::memory_order_release);
  return LibXR::ErrorCode::OK;
}

LibXR::ErrorCode DMMotor::Enable()
{
  const LibXR::ErrorCode result = WriteModeFrame(ModeRequest::ENABLE);
  if (result == LibXR::ErrorCode::OK)
  {
    desired_enabled_.store(true, std::memory_order_release);
  }
  return result;
}

LibXR::ErrorCode DMMotor::Disable()
{
  const LibXR::ErrorCode result = WriteModeFrame(ModeRequest::DISABLE);
  if (result == LibXR::ErrorCode::OK)
  {
    desired_enabled_.store(false, std::memory_order_release);
  }
  return result;
}

LibXR::ErrorCode DMMotor::ClearError()
{
  return WriteModeFrame(ModeRequest::CLEAR_ERROR);
}

LibXR::ErrorCode DMMotor::Stop()
{
  switch (control_mode_)
  {
    case ControlMode::MIT:
      // 失能就是最彻底的停止。一个周期性命令槽无法保证"先零力矩、再失能"的先后，
      // 与其发一帧注定被覆盖的零力矩，不如直接失能。
      return Disable();

    case ControlMode::ONE_TO_FOUR:
      return SetRawCurrent(0);

    case ControlMode::POSITION_VELOCITY:
      // 位置速度模式下命令的是位置。没有反馈就不知道电机在哪里，此时下发 0 会让
      // 电机以最大速度冲向零点——所以必须先有反馈，然后原地停住。
      if (!IsFeedbackReceived())
      {
        invalid_command_count_.fetch_add(1, std::memory_order_relaxed);
        return LibXR::ErrorCode::STATE_ERR;
      }
      return SetPositionVelocity(last_position_rad_.load(std::memory_order_acquire), 0.0f,
                                 last_torque_limit_nm_.load(std::memory_order_relaxed));
  }

  return LibXR::ErrorCode::NOT_SUPPORT;
}

// ---- 接收 / Receive path ----

std::optional<Module::CanManager::FilterConfig> DMMotor::GetRxFilter() const
{
  return Module::CanManager::FilterConfig{.mode = LibXR::CAN::FilterMode::ID_RANGE,
                                          .start_id_mask = feedback_id_,
                                          .end_id_mask = feedback_id_,
                                          .type = LibXR::CAN::Type::STANDARD};
}

void DMMotor::OnRxFrame(uint32_t id, LibXR::CAN::Type type, const std::byte* data,
                        std::size_t len)
{
  UNUSED(type);

  // 过滤器可能比这里宽（例如别的模块也订阅了同一区间），标识不符直接放过
  if (id != feedback_id_)
  {
    return;
  }
  if (data == nullptr || len < FEEDBACK_LENGTH)
  {
    invalid_frame_count_.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  switch (control_mode_)
  {
    // MIT 与位置速度是同一套原生协议，反馈帧格式一致
    case ControlMode::MIT:
    case ControlMode::POSITION_VELOCITY:
      DecodeNativeFeedback(data);
      return;
    case ControlMode::ONE_TO_FOUR:
      DecodeOneToFourFeedback(data);
      return;
  }
}

void DMMotor::PublishFeedback(const SolvedFeedback& feedback)
{
  last_position_rad_.store(feedback.position_rad, std::memory_order_relaxed);
  last_status_raw_.store(static_cast<uint8_t>(feedback.status),
                         std::memory_order_relaxed);
  last_enabled_.store(feedback.enabled, std::memory_order_relaxed);
  last_feedback_ms_.store(CurrentMilliseconds(), std::memory_order_relaxed);
  feedback_received_.store(true, std::memory_order_release);

  // 反馈确认了模式帧生效，就把命令槽还给控制命令
  if (feedback.status_valid)
  {
    ResolveModeRequest(feedback.status);
  }

  // PublishFromCallback 取非常量引用，这里发布一份副本
  SolvedFeedback payload = feedback;
  feedback_topic_.PublishFromCallback(payload, true);
}

/// 原生反馈：ID | 状态 | 位置 16 位 | 速度 12 位 | 力矩 12 位 | MOS 温度 | 线圈温度
/// Native feedback: id | status | 16-bit position | 12-bit velocity | 12-bit torque |
/// temps。MIT 与位置速度模式共用这一帧格式，只有发送方向不同。
void DMMotor::DecodeNativeFeedback(const std::byte* data)
{
  const auto byte_at = [data](std::size_t index)
  { return static_cast<uint16_t>(data[index]); };

  const uint8_t header = static_cast<uint8_t>(data[0]);
  const uint8_t frame_motor_id = header & 0x0F;
  const uint8_t status_code = (header >> 4) & 0x0F;

  // 多台电机可以共用同一个主机反馈标识，低 4 位才是电机 ID。不是自己的帧就放过。
  if (frame_motor_id != (motor_id_ & 0x0F))
  {
    return;
  }

  const auto position_uint = static_cast<uint16_t>((byte_at(1) << 8) | byte_at(2));
  const auto velocity_uint =
      static_cast<uint16_t>((byte_at(3) << 4) | ((byte_at(4) >> 4) & 0x0F));
  const auto torque_uint = static_cast<uint16_t>(((byte_at(4) & 0x0F) << 8) | byte_at(5));

  const Status status = DecodeStatus(status_code);

  SolvedFeedback feedback{};
  feedback.position_rad =
      MotorToOutputPosition(UintToFloat(position_uint, -p_max_, p_max_, 16));
  feedback.velocity_rad_per_sec =
      MotorToOutputVelocity(UintToFloat(velocity_uint, -v_max_, v_max_, 12));
  feedback.torque_nm = MotorToOutputTorque(UintToFloat(torque_uint, -t_max_, t_max_, 12));
  feedback.mos_temperature_c = static_cast<uint8_t>(data[6]);
  feedback.rotor_temperature_c = static_cast<uint8_t>(data[7]);
  feedback.status = status;
  feedback.control_mode = control_mode_;
  feedback.enabled = (status == Status::ENABLED);
  feedback.status_valid = true;
  feedback.mos_temperature_valid = true;
  feedback.rotor_temperature_valid = true;

  PublishFeedback(feedback);
}

/// 一拖四反馈：位置 16 位（8192 线）| 转速 RPM | 力矩 0.01 Nm | 温度 | 错误码
/// 1-to-4 feedback: 16-bit position (8192 counts) | RPM | 0.01 Nm | temperature | error
void DMMotor::DecodeOneToFourFeedback(const std::byte* data)
{
  const auto byte_at = [data](std::size_t index)
  { return static_cast<uint16_t>(data[index]); };

  const auto position = static_cast<uint16_t>((byte_at(0) << 8) | byte_at(1));
  const auto velocity_rpm =
      static_cast<int16_t>(static_cast<uint16_t>((byte_at(2) << 8) | byte_at(3)));
  const auto torque_raw =
      static_cast<int16_t>(static_cast<uint16_t>((byte_at(4) << 8) | byte_at(5)));
  const auto temperature = static_cast<uint8_t>(data[6]);
  const auto error_code = static_cast<uint8_t>(data[7]);

  // 单圈计数回绕展开 / Unwrap the single-turn counter
  if (is_first_one_to_four_feedback_)
  {
    last_one_to_four_position_ = position;
    is_first_one_to_four_feedback_ = false;
  }
  else
  {
    const int32_t delta =
        static_cast<int32_t>(position) - static_cast<int32_t>(last_one_to_four_position_);
    if (delta > ONE_TO_FOUR_COUNTS_PER_REVOLUTION / 2)
    {
      --one_to_four_circle_count_;
    }
    else if (delta < -ONE_TO_FOUR_COUNTS_PER_REVOLUTION / 2)
    {
      ++one_to_four_circle_count_;
    }
    last_one_to_four_position_ = position;
  }

  const int64_t unwrapped =
      one_to_four_circle_count_ * ONE_TO_FOUR_COUNTS_PER_REVOLUTION + position;

  constexpr float COUNT_TO_RAD = 2.0f * std::numbers::pi_v<float> /
                                 static_cast<float>(ONE_TO_FOUR_COUNTS_PER_REVOLUTION);
  constexpr float RPM_TO_RAD_PER_SEC = 2.0f * std::numbers::pi_v<float> / 60.0f;
  constexpr float TORQUE_RAW_TO_A = 20.5f / 16384.f;

  // 一拖四板卡在末字节报错误码，0 表示无错误。MIT 状态码表里 0 是"失能"，语义不同，
  // 这里显式映射成"使能"，避免把正常运行读成失能。
  const Status status = (error_code == 0) ? Status::ENABLED : DecodeStatus(error_code);

  SolvedFeedback feedback{};
  feedback.position_rad =
      MotorToOutputPosition(static_cast<float>(unwrapped) * COUNT_TO_RAD);
  feedback.velocity_rad_per_sec = 
      MotorToOutputVelocity(static_cast<float>(velocity_rpm) * RPM_TO_RAD_PER_SEC);
  feedback.torque_nm =
      static_cast<float>(torque_raw) * TORQUE_RAW_TO_A * current_to_torque_;
  feedback.mos_temperature_c = temperature;
  feedback.rotor_temperature_c = 0;
  feedback.status = status;
  feedback.control_mode = ControlMode::ONE_TO_FOUR;
  feedback.enabled = (status == Status::ENABLED);
  feedback.status_valid = true;
  feedback.mos_temperature_valid = true;
  feedback.rotor_temperature_valid = false;

  PublishFeedback(feedback);
}

// ---- 诊断上报 / Diagnostics reporting ----

void DMMotor::OnMonitor()
{
  const uint32_t now = CurrentMilliseconds();

  // 无效命令与坏帧计数只在变化时上报，避免每个周期刷屏
  const uint32_t invalid_commands =
      invalid_command_count_.load(std::memory_order_relaxed);
  const uint32_t invalid_frames = invalid_frame_count_.load(std::memory_order_relaxed);
  if (invalid_commands != reported_invalid_command_count_ ||
      invalid_frames != reported_invalid_frame_count_)
  {
    LibXR::STDIO::Printf<"DMMotor[%u]: rejected commands=%u, malformed frames=%u\n">(
        static_cast<unsigned>(motor_id_), static_cast<unsigned>(invalid_commands),
        static_cast<unsigned>(invalid_frames));
    reported_invalid_command_count_ = invalid_commands;
    reported_invalid_frame_count_ = invalid_frames;
  }

  if (!feedback_received_.load(std::memory_order_acquire))
  {
    if (now - created_ms_ > FEEDBACK_TIMEOUT_MS && !feedback_timeout_reported_)
    {
      LibXR::STDIO::Printf<"DMMotor[%u]: feedback never received\n">(
          static_cast<unsigned>(motor_id_));
      feedback_timeout_reported_ = true;
    }
    return;
  }

  if (now - last_feedback_ms_.load(std::memory_order_relaxed) > FEEDBACK_TIMEOUT_MS)
  {
    if (!feedback_timeout_reported_)
    {
      LibXR::STDIO::Printf<"DMMotor[%u]: feedback timeout\n">(
          static_cast<unsigned>(motor_id_));
      feedback_timeout_reported_ = true;
    }
  }
  else if (feedback_timeout_reported_)
  {
    LibXR::STDIO::Printf<"DMMotor[%u]: feedback recovered\n">(
        static_cast<unsigned>(motor_id_));
    feedback_timeout_reported_ = false;
  }

  // 三种模式的反馈帧都带状态字段，状态变化时上报一次
  const Status status = DecodeStatus(last_status_raw_.load(std::memory_order_relaxed));
  if (status != reported_status_)
  {
    LibXR::STDIO::Printf<"DMMotor[%u]: status=%u\n">(static_cast<unsigned>(motor_id_),
                                                     static_cast<unsigned>(status));
    reported_status_ = status;
  }

  // 只有 MIT 模式由本模块下发使能/失能，其余模式无从比对
  if (control_mode_ == ControlMode::MIT)
  {
    const bool desired = desired_enabled_.load(std::memory_order_acquire);
    const bool actual = last_enabled_.load(std::memory_order_relaxed);
    if (desired != actual)
    {
      if (!enable_mismatch_reported_)
      {
        LibXR::STDIO::Printf<"DMMotor[%u]: enable mismatch, want=%u got=%u\n">(
            static_cast<unsigned>(motor_id_), static_cast<unsigned>(desired),
            static_cast<unsigned>(actual));
        enable_mismatch_reported_ = true;
      }
    }
    else if (enable_mismatch_reported_)
    {
      LibXR::STDIO::Printf<"DMMotor[%u]: enable state agrees again\n">(
          static_cast<unsigned>(motor_id_));
      enable_mismatch_reported_ = false;
    }
  }
}

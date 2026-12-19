#include "vision.hpp"

#include <cmath>
#include <cstring>
#include <memory>

#include "imu.hpp"
#include "stdio.hpp"
#include "thread.hpp"
#include "topic.hpp"

namespace vision
{

namespace
{
constexpr uint8_t kHeader0 = 'S';
constexpr uint8_t kHeader1 = 'P';
constexpr uint16_t kCrcInit = 0xFFFF;
constexpr uint16_t kCrcPoly = 0x8408;
constexpr uint32_t kSendPeriodMs = 5;      // 200 Hz
constexpr uint32_t kPrintPeriodMs = 500;   // 调试打印周期
constexpr float kTwoPi = 6.2831853071795864769f;
constexpr float kDefaultBulletSpeed = 23.0f;  // 未接裁判系统时的占位值
}  // namespace

uint16_t Crc16(const uint8_t* data, std::size_t length)
{
  uint16_t crc = kCrcInit;
  for (std::size_t i = 0; i < length; ++i)
  {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit)
    {
      if ((crc & 1U) != 0U)
      {
        crc = static_cast<uint16_t>((crc >> 1) ^ kCrcPoly);
      }
      else
      {
        crc = static_cast<uint16_t>(crc >> 1);
      }
    }
  }
  return crc;
}

Vision_C::Vision_C(LibXR::UART& uart, uint32_t command_timeout_ms)
    : uart_(&uart),
      read_callback_(LibXR::ReadOperation::Callback::Create(OnRead, this)),
      read_op_(read_callback_),
      command_timeout_ms_(command_timeout_ms)
{
}

Vision_C::~Vision_C() = default;

bool Vision_C::Init(uint32_t now_ms)
{
  if (initialized_)
  {
    return true;
  }

  // VQF 主题由 XRobot 模块创建；线程在这里等待，拿到后再建立 IMU 订阅。
  while (LibXR::Topic::Find("vqf_output") == nullptr)
  {
    LibXR::Thread::Sleep(1);
  }
  imu_ = std::make_unique<imu::IMU_C>();

  telemetry_ = Telemetry{};
  telemetry_.mode = 0;
  telemetry_.enemy_color = 0;
  telemetry_.bullet_speed = kDefaultBulletSpeed;
  yaw_initialized_ = false;
  last_yaw_raw_ = 0.0f;
  yaw_continuous_ = 0.0f;
  last_send_ms_ = now_ms;
  last_print_ms_ = now_ms;
  initialized_ = true;
  return true;
}

void Vision_C::Loop(uint32_t now_ms)
{
  if (!initialized_)
  {
    return;
  }

  Update(now_ms);

  if (imu_ && imu_->Update(now_ms))
  {
    const auto& euler = imu_->GetEulerAngles();
    const auto& q = imu_->GetOutput().orientation_6d;

    if (!yaw_initialized_)
    {
      yaw_continuous_ = euler.Yaw_Angle;
      last_yaw_raw_ = euler.Yaw_Angle;
      yaw_initialized_ = true;
    }
    else
    {
      yaw_continuous_ += std::remainder(euler.Yaw_Angle - last_yaw_raw_, kTwoPi);
      last_yaw_raw_ = euler.Yaw_Angle;
    }

    telemetry_.q[0] = q.w;
    telemetry_.q[1] = q.x;
    telemetry_.q[2] = q.y;
    telemetry_.q[3] = q.z;
    telemetry_.yaw = yaw_continuous_;
    telemetry_.yaw_vel = euler.Yaw_Speed;
    telemetry_.pitch = euler.Pitch_Angle;
    telemetry_.pitch_vel = euler.Pitch_Speed;
  }

  if (now_ms - last_send_ms_ >= kSendPeriodMs)
  {
    last_send_ms_ = now_ms;
    (void)Send(telemetry_);
  }

  if (now_ms - last_print_ms_ >= kPrintPeriodMs)
  {
    last_print_ms_ = now_ms;
    Command command{};
    const bool valid = GetCommand(command, now_ms);
    LibXR::STDIO::Printf<"VISION rxFrames=%u crcErr=%u txDrop=%u valid=%u mode=%u fire=%u\r\n">(
        static_cast<unsigned>(RxFrames()), static_cast<unsigned>(CrcErrors()),
        static_cast<unsigned>(TxDrops()), static_cast<unsigned>(valid),
        static_cast<unsigned>(command.mode), static_cast<unsigned>(command.fire));
  }
}

void Vision_C::OnRead(bool in_isr, Vision_C* self, LibXR::ErrorCode result)
{
  (void)in_isr;
  self->rx_ok_.store(result == LibXR::ErrorCode::OK, std::memory_order_release);
  self->rx_pending_.store(false, std::memory_order_release);
  self->rx_ready_.store(true, std::memory_order_release);
}

void Vision_C::ArmRead()
{
  if (uart_ == nullptr || uart_->read_port_ == nullptr ||
      !uart_->read_port_->Readable() ||
      uart_->read_port_->Capacity() < rx_frame_.size())
  {
    rx_pending_.store(false, std::memory_order_release);
    return;
  }
  rx_ready_.store(false, std::memory_order_release);

  rx_pending_.store(true, std::memory_order_release);
  const auto result =
      uart_->Read({rx_frame_.data(), rx_frame_.size()}, read_op_, false);
  if (result != LibXR::ErrorCode::OK)
  {
    rx_pending_.store(false, std::memory_order_release);
  }
}

void Vision_C::Update(uint32_t now_ms)
{
  if (!rx_pending_.load(std::memory_order_acquire) &&
      !rx_ready_.load(std::memory_order_acquire))
  {
    ArmRead();
  }

  // Read 在已有数据时会同步完成并立刻触发回调，所以这里要循环处理。
  while (rx_ready_.exchange(false, std::memory_order_acq_rel))
  {
    if (rx_ok_.load(std::memory_order_acquire))
    {
      AppendAndParse(rx_frame_.data(), rx_frame_.size(), now_ms);
    }
    ArmRead();
  }
}

void Vision_C::Drop(std::size_t count)
{
  if (count >= rx_size_)
  {
    rx_size_ = 0;
    return;
  }
  std::memmove(rx_buffer_.data(), rx_buffer_.data() + count, rx_size_ - count);
  rx_size_ -= count;
}

void Vision_C::AppendAndParse(const uint8_t* data, std::size_t size, uint32_t now_ms)
{
  if (size > rx_buffer_.size() - rx_size_)
  {
    const std::size_t drop =
        rx_size_ + size - rx_buffer_.size();
    Drop(drop);
  }
  std::memcpy(rx_buffer_.data() + rx_size_, data, size);
  rx_size_ += size;
  Parse(now_ms);
}

void Vision_C::Parse(uint32_t now_ms)
{
  while (rx_size_ > 0U)
  {
    if (rx_buffer_[0] != kHeader0)
    {
      Drop(1);
      continue;
    }
    if (rx_size_ < 2U)
    {
      break;
    }
    if (rx_buffer_[1] != kHeader1)
    {
      Drop(1);
      continue;
    }
    if (rx_size_ < kVisionToGimbalSize)
    {
      break;
    }

    const uint16_t received_crc =
        static_cast<uint16_t>(rx_buffer_[kVisionToGimbalSize - 2U]) |
        static_cast<uint16_t>(static_cast<uint16_t>(rx_buffer_[kVisionToGimbalSize - 1U])
                              << 8U);
    if (Crc16(rx_buffer_.data(), kVisionToGimbalSize - sizeof(uint16_t)) != received_crc)
    {
      crc_errors_.fetch_add(1, std::memory_order_relaxed);
      Drop(1);
      continue;
    }

    VisionToGimbal packet{};
    std::memcpy(&packet, rx_buffer_.data(), sizeof(packet));

    {
      LibXR::Mutex::LockGuard lock(command_mutex_);
      command_.mode = packet.mode;
      command_.fire = packet.fire;
      command_.yaw = packet.yaw;
      command_.yaw_vel = packet.yaw_vel;
      command_.yaw_acc = packet.yaw_acc;
      command_.pitch = packet.pitch;
      command_.pitch_vel = packet.pitch_vel;
      command_.pitch_acc = packet.pitch_acc;
      command_.shoot_count = packet.shoot_count;
      command_.receive_ms = now_ms;
      last_command_ms_ = now_ms;
      has_command_ = true;
    }

    rx_frames_.fetch_add(1, std::memory_order_relaxed);
    Drop(kVisionToGimbalSize);
  }
}

bool Vision_C::Send(const Telemetry& telemetry)
{
  if (uart_ == nullptr || uart_->write_port_ == nullptr)
  {
    return false;
  }

  GimbalToVision frame{};
  frame.head[0] = kHeader0;
  frame.head[1] = kHeader1;
  frame.mode = telemetry.mode;
  frame.enemy_color = telemetry.enemy_color;
  std::memcpy(frame.q, telemetry.q.data(), sizeof(frame.q));
  frame.yaw = telemetry.yaw;
  frame.yaw_vel = telemetry.yaw_vel;
  frame.pitch = telemetry.pitch;
  frame.pitch_vel = telemetry.pitch_vel;
  frame.bullet_speed = telemetry.bullet_speed;
  frame.bullet_count = telemetry.bullet_count;
  frame.already_shoot_count = telemetry.already_shoot_count;
  frame.crc16 = Crc16(reinterpret_cast<const uint8_t*>(&frame),
                      sizeof(frame) - sizeof(frame.crc16));

  const auto result = uart_->Write(
      {reinterpret_cast<const uint8_t*>(&frame), sizeof(frame)}, write_op_, false);
  if (result != LibXR::ErrorCode::OK)
  {
    tx_drops_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  return true;
}

bool Vision_C::GetCommand(Command& command, uint32_t now_ms) const
{
  LibXR::Mutex::LockGuard lock(command_mutex_);
  if (!has_command_)
  {
    return false;
  }
  if (static_cast<uint32_t>(now_ms - last_command_ms_) > command_timeout_ms_)
  {
    return false;
  }
  command = command_;
  return true;
}

}  // namespace vision

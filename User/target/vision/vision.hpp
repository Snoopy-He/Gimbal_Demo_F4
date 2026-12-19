#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "mutex.hpp"
#include "operation.hpp"
#include "uart.hpp"

namespace imu
{
class IMU_C;
}

namespace vision
{

constexpr std::size_t kGimbalToVisionSize = 45;
constexpr std::size_t kVisionToGimbalSize = 31;

// 电控 -> 视觉，固定 45 字节，packed 小端。
struct __attribute__((packed)) GimbalToVision
{
  uint8_t head[2];
  uint8_t mode;
  uint8_t enemy_color;
  float q[4];
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
  uint8_t already_shoot_count;
  uint16_t crc16;
};

// 视觉 -> 电控，固定 31 字节，packed 小端。
struct __attribute__((packed)) VisionToGimbal
{
  uint8_t head[2];
  uint8_t mode;
  uint8_t fire;
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  uint8_t shoot_count;
  uint16_t crc16;
};

static_assert(sizeof(GimbalToVision) == kGimbalToVisionSize);
static_assert(sizeof(VisionToGimbal) == kVisionToGimbalSize);

// CRC16：初值 0xFFFF，反射多项式 0x8408，无最终异或。
uint16_t Crc16(const uint8_t* data, std::size_t length);

// 发送给视觉时由任务填写的逻辑数据。
struct Telemetry
{
  uint8_t mode = 0;
  uint8_t enemy_color = 0;
  std::array<float, 4> q{1.0f, 0.0f, 0.0f, 0.0f};
  float yaw = 0.0f;
  float yaw_vel = 0.0f;
  float pitch = 0.0f;
  float pitch_vel = 0.0f;
  float bullet_speed = 0.0f;
  uint16_t bullet_count = 0;
  uint8_t already_shoot_count = 0;
};

// 解析后的下行命令；receive_ms 是本机接收时间，不在线上。
struct Command
{
  uint8_t mode = 0;
  uint8_t fire = 0;
  float yaw = 0.0f;
  float yaw_vel = 0.0f;
  float yaw_acc = 0.0f;
  float pitch = 0.0f;
  float pitch_vel = 0.0f;
  float pitch_acc = 0.0f;
  uint8_t shoot_count = 0;
  uint32_t receive_ms = 0;
};

// 视觉串口链路：协议收发、流解析、CRC、最新命令和接收超时。
// Update/Send 只在同一个任务上下文调用；OnRead 只由 LibXR 读回调调用。
class Vision_C
{
 public:
  explicit Vision_C(LibXR::UART& uart, uint32_t command_timeout_ms = 100);
  ~Vision_C();

  // 等待 IMU 主题并建立订阅；之后只需要周期性调用 Loop。
  bool Init(uint32_t now_ms);

  // 参考 Gimbal/Shoot 的主循环入口：接收、更新遥测并定时上报。
  void Loop(uint32_t now_ms);

  // 周期调用（建议 1 ms）。负责重新挂接收和解析，不阻塞。
  void Update(uint32_t now_ms);

  // 组装并发送一帧 45 字节上报；队列满/忙时返回 false，不阻塞。
  bool Send(const Telemetry& telemetry);

  // 复制最新一帧；超过 command_timeout_ms 未收到有效帧则返回 false。
  bool GetCommand(Command& command, uint32_t now_ms) const;

  uint32_t RxFrames() const { return rx_frames_.load(std::memory_order_relaxed); }
  uint32_t CrcErrors() const { return crc_errors_.load(std::memory_order_relaxed); }
  uint32_t TxDrops() const { return tx_drops_.load(std::memory_order_relaxed); }

 private:
  static void OnRead(bool in_isr, Vision_C* self, LibXR::ErrorCode result);
  void ArmRead();
  void AppendAndParse(const uint8_t* data, std::size_t size, uint32_t now_ms);
  void Parse(uint32_t now_ms);
  void Drop(std::size_t count);

  static constexpr std::size_t kRxBufferSize = 128;

  LibXR::UART* uart_;
  LibXR::ReadOperation::Callback read_callback_;
  LibXR::ReadOperation read_op_;
  LibXR::WriteOperation write_op_;

  std::array<uint8_t, kVisionToGimbalSize> rx_frame_{};
  std::atomic<bool> rx_pending_{false};
  std::atomic<bool> rx_ready_{false};
  std::atomic<bool> rx_ok_{false};

  std::array<uint8_t, kRxBufferSize> rx_buffer_{};
  std::size_t rx_size_ = 0;

  mutable LibXR::Mutex command_mutex_;
  Command command_{};
  uint32_t last_command_ms_ = 0;
  uint32_t command_timeout_ms_ = 100;
  bool has_command_ = false;

  std::unique_ptr<imu::IMU_C> imu_;
  Telemetry telemetry_{};
  bool yaw_initialized_ = false;
  float last_yaw_raw_ = 0.0f;
  float yaw_continuous_ = 0.0f;
  uint32_t last_send_ms_ = 0;
  uint32_t last_print_ms_ = 0;
  bool initialized_ = false;

  std::atomic<uint32_t> rx_frames_{0};
  std::atomic<uint32_t> crc_errors_{0};
  std::atomic<uint32_t> tx_drops_{0};
};

}  // namespace vision

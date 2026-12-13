// DT7 和天地飞遥控输入适配：有效帧、通道归一化及掉线检测。
#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "libxr.hpp"
#include "config/remote_config.hpp"

#include "RemoteControl.hpp"

/* 历史问题：断联时沿用最后一帧会让云台继续运动，因此 Ch() 离线返回 0。 */

namespace drv
{
// 按原 DT7 解码器的范围规则检查候选帧；协议本身没有校验和。
constexpr bool Dt7FrameAccepted(const std::array<uint8_t, 18>& b,
                                uint16_t minimum, uint16_t maximum)
{
  const uint16_t channels[] = {
      uint16_t((b[0] | (b[1] << 8)) & 0x07ff),
      uint16_t(((b[1] >> 3) | (b[2] << 5)) & 0x07ff),
      uint16_t(((b[2] >> 6) | (b[3] << 2) | (b[4] << 10)) & 0x07ff),
      uint16_t(((b[4] >> 1) | (b[5] << 7)) & 0x07ff)};
  if (((b[5] >> 4) & 3u) == 0u || ((b[5] >> 6) & 3u) == 0u ||
      b[12] > 1u || b[13] > 1u) return false;
  for (const uint16_t value : channels)
    if (value < minimum || value > maximum) return false;
  return true;
}

// 只有序号变化的有效帧才更新遥控状态和解码时间。
constexpr bool IsNewRemoteFrame(bool previously_seen, uint32_t last_sequence,
                                bool has_valid_frame, uint32_t sequence)
{
  return has_valid_frame && (!previously_seen || sequence != last_sequence);
}

// 附带帧序号和解码时间，避免重复发布的旧数据刷新帧龄。
struct CheckedDt7Data
{
  Module::Remote::DT7::sRemoteInfo frame{};
  uint32_t sequence = 0u;
  uint32_t decoded_ms = 0u;
  bool has_valid_frame = false;
};
static_assert(std::is_trivially_copyable_v<CheckedDt7Data>);

// 复用模块的 DT7 解码器，为有效帧增加可供掉线检测的元信息。
class CheckedDt7
{
 public:
  using ProcessedType = CheckedDt7Data;
  static constexpr std::size_t FrameSize = Module::Remote::DT7::Remote::FrameSize;
  static_assert(FrameSize == 18u);

  ProcessedType SBUSToRC(LibXR::SPSCQueue<std::byte>& queue)
  {
    std::array<std::byte, FrameSize> bytes{};
    std::array<uint8_t, FrameSize> values{};
    bool valid = queue.PeekBatch(bytes.data(), bytes.size()) == LibXR::ErrorCode::OK;
    if (valid)
    {
      for (std::size_t i = 0; i < FrameSize; ++i)
        values[i] = static_cast<uint8_t>(bytes[i]);
      valid = Dt7FrameAccepted(values, Module::Remote::DT7::RC_CH_VALUE_MIN,
                               Module::Remote::DT7::RC_CH_VALUE_MAX);
    }
    // 同一消费者先检查队首，模块解码器再消费同一候选帧。
    const auto decoded = decoder_.SBUSToRC(queue);
    if (valid)
    {
      latest_.frame = decoded;
      ++latest_.sequence;
      latest_.decoded_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
      latest_.has_valid_frame = true;
    }
    return latest_;
  }
  ProcessedType GetProcessedData() const { return latest_; }

 private:
  Module::Remote::DT7::Remote decoder_{};
  ProcessedType latest_{};
};
static_assert(Module::Remote::Remote<CheckedDt7>);

struct CheckedEt08aData
{
  std::array<int16_t, 8> channels{};
  uint32_t sequence = 0u;
  uint32_t decoded_ms = 0u;
  bool has_valid_frame = false;
};

// 沿用底盘 W.BUS 格式，只有新有效帧才刷新序号与解码时间。
class CheckedEt08a
{
 public:
  using ProcessedType = CheckedEt08aData;
  static constexpr std::size_t FrameSize = 25u;
  ProcessedType GetProcessedData() const { return latest_; }
  ProcessedType SBUSToRC(LibXR::SPSCQueue<std::byte>& queue)
  {
    std::array<std::byte, FrameSize> frame{};
    if (queue.PeekBatch(frame.data(), frame.size()) != LibXR::ErrorCode::OK) return latest_;
    const auto byte = [&frame](size_t i) { return std::to_integer<uint8_t>(frame[i]); };
    if (byte(0) != 0x0fu || byte(24) != 0u)
    {
      std::byte discarded{};
      (void)queue.Pop(discarded);
      return latest_;
    }
    (void)queue.PopBatch(frame.data(), frame.size());
    // 底盘工程按 W.BUS 标志位剔除失联和失控帧。
    if ((byte(23) & 0xfcu) != 0u) return latest_;
    for (size_t channel = 0; channel < latest_.channels.size(); ++channel)
    {
      uint16_t value = 0u;
      for (unsigned bit = 0; bit < 11u; ++bit)
      {
        const size_t offset = channel * 11u + bit;
        value |= static_cast<uint16_t>(((byte(1u + offset / 8u) >> (offset % 8u)) & 1u) << bit);
      }
      latest_.channels[channel] = static_cast<int16_t>(value);
    }
    ++latest_.sequence;
    latest_.decoded_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    latest_.has_valid_frame = true;
    return latest_;
  }
 private:
  ProcessedType latest_{};
};
static_assert(Module::Remote::Remote<CheckedEt08a>);

inline int Et08aSwitchPosition(int raw)
{
  if (raw >= 0 && raw <= 600) return Module::Remote::DT7::UP;
  if (raw >= 904 && raw <= 1144) return Module::Remote::DT7::MID;
  if (raw >= 1448 && raw <= 2047) return Module::Remote::DT7::DOWN;
  return 0;
}

inline float NormalizeEt08a(int centered)
{
  const float value = centered / (centered < 0 ? 671.0f : 670.0f);
  return std::clamp(value, -1.0f, 1.0f);
}

// 保持 XRobot 原遥控模块的构造参数，仅替换带有效帧元信息的解码类型。
template <typename OriginalRemote>
class CheckedRemoteControl final : public ::RemoteControl<
    std::conditional_t<kUseEt08a, CheckedEt08a, CheckedDt7>>
{
  static_assert(std::is_same_v<OriginalRemote, Module::Remote::DT7::Remote>);
  using SelectedRemote = std::conditional_t<kUseEt08a, CheckedEt08a, CheckedDt7>;
 public:
  using ::RemoteControl<SelectedRemote>::RemoteControl;
};


/* DBUS 原始通道顺序。 */
enum RcChannel : int
{
  kRcRightX = 0,
  kRcRightY = 1,
  kRcLeftX = 2,
  kRcLeftY = 3,
  kRcWheel = 4,
  kRcChannelNum = 5,
};

/* 使用模块拨杆枚举；0 表示无效。 */
inline constexpr int kSwUp = Module::Remote::DT7::UP;
inline constexpr int kSwDown = Module::Remote::DT7::DOWN;
inline constexpr int kSwMid = Module::Remote::DT7::MID;

/* 遥控快照，供任务层读取。 */
struct RcSnapshot
{
  bool online = false;
  bool seen = false;
  float ch[kRcChannelNum] = {};    /* 归一化 [-1,1]。 */
  int16_t raw[kRcChannelNum] = {}; /* 原始值 ±660。 */
  int16_t et_raw[8] = {};          /* 天地飞 CH1～CH8 原始值，离线时保留最后一帧。 */
  int sw[2] = {0, 0};
  int16_t mouse_x = 0, mouse_y = 0, mouse_z = 0;
  uint8_t press_l = 0, press_r = 0;
  uint16_t key = 0;
  uint32_t frames = 0;
  uint32_t age_ms = 0;
};

/* ADRC 档位：天地飞 CH5 上档（W.BUS 原始约 353，归一化约 -100），改下档就用 kSwDown。 */
inline constexpr int kEt08aAdrcSwitch = kSwUp;

/* 只有遥控在线且 CH5 停在该档位才选 ADRC；其他档位、掉线或 DT7 一律用原 PD。 */
inline bool AdrcSelected(bool online, const RcSnapshot& snapshot)
{
  if constexpr (!kUseEt08a) return false;
  return online &&
         Et08aSwitchPosition(snapshot.et_raw[kEt08aAdrcChannel - 1]) == kEt08aAdrcSwitch;
}

class Rc
{
 public:
  /* 初始化队列订阅者。历史问题：topic 拼错静默失联；SyncSubscriber+Wait(0) 漏帧。 */
  void Init()
  {
    if constexpr (kUseEt08a)
    {
      et_queue_ = new LibXR::SPSCQueue<CheckedEt08aData>(kRcQueueDepth);
      sub_ = new LibXR::Topic::QueuedSubscriber(
          LibXR::Topic::CreateTopic<CheckedEt08aData>(kTopicName), *et_queue_);
      return;
    }
    q_ = new LibXR::SPSCQueue<CheckedDt7Data>(kRcQueueDepth);
    sub_ = new LibXR::Topic::QueuedSubscriber(
        LibXR::Topic::CreateTopic<CheckedDt7Data>(kTopicName), *q_);
  }

  /* 控制环每周期排空队列，只保留最新帧并更新在线状态。 */
  void Update()
  {
    if constexpr (kUseEt08a)
    {
      CheckedEt08aData newest{};
      while (et_queue_ != nullptr && et_queue_->Pop(newest) == LibXR::ErrorCode::OK)
      {
        if (!IsNewRemoteFrame(snap_.seen, last_sequence_, newest.has_valid_frame, newest.sequence)) continue;
        last_sequence_ = newest.sequence;
        last_rx_ = LibXR::MillisecondTimestamp(newest.decoded_ms);
        snap_.seen = true;
        ++snap_.frames;
        for (size_t i = 0; i < newest.channels.size(); ++i)
          snap_.et_raw[i] = newest.channels[i];
        constexpr int channels[] = {kEt08aRightX, kEt08aRightY, kEt08aLeftX, kEt08aLeftY};
        for (int i = 0; i < 4; ++i)
        {
          snap_.raw[i] = newest.channels[channels[i] - 1] - 1024;
          snap_.ch[i] = NormalizeEt08a(snap_.raw[i]);
        }
        snap_.sw[0] = Et08aSwitchPosition(newest.channels[kEt08aArmChannel - 1]);
        // 本次只接入云台控制，ET08A 不触发发射和视觉档位。
        snap_.sw[1] = kSwMid;
      }
      const auto now = LibXR::Timebase::GetMilliseconds();
      snap_.age_ms = static_cast<uint32_t>((now - last_rx_).ToMillisecond());
      const bool was_online = snap_.online;
      snap_.online = snap_.seen && snap_.age_ms < kRcOfflineMs;
      just_lost_ = was_online && !snap_.online;
      return;
    }
    CheckedDt7Data newest{};
    while (q_ != nullptr && q_->Pop(newest) == LibXR::ErrorCode::OK)
    {
      if (!IsNewRemoteFrame(snap_.seen, last_sequence_, newest.has_valid_frame,
                            newest.sequence)) continue;
      last_ = newest.frame;
      last_sequence_ = newest.sequence;
      last_rx_ = LibXR::MillisecondTimestamp(newest.decoded_ms);
      snap_.seen = true;
      ++snap_.frames;
    }

    const LibXR::MillisecondTimestamp now = LibXR::Timebase::GetMilliseconds();
    /* 旧快照重复发布不能刷新帧龄；时间取有效候选帧的解码时刻。 */
    snap_.age_ms = static_cast<uint32_t>((now - last_rx_).ToMillisecond());
    const bool was_online = snap_.online;
    snap_.online = snap_.seen && (snap_.age_ms < kRcOfflineMs);
    just_lost_ = was_online && !snap_.online;

    for (int i = 0; i < kRcChannelNum; ++i)
    {
      snap_.raw[i] = last_.rc.ch[i];
      float v = static_cast<float>(last_.rc.ch[i]) / kRcFull;
      if (v > 1.0f) v = 1.0f;
      if (v < -1.0f) v = -1.0f;
      snap_.ch[i] = v;
    }
    snap_.sw[0] = static_cast<int>(last_.rc.s[0]);
    snap_.sw[1] = static_cast<int>(last_.rc.s[1]);
    snap_.mouse_x = last_.mouse.x;
    snap_.mouse_y = last_.mouse.y;
    snap_.mouse_z = last_.mouse.z;
    snap_.press_l = last_.mouse.press_l;
    snap_.press_r = last_.mouse.press_r;
    snap_.key = last_.key.v;
  }

  /* 离线返回 0，防止继续使用最后一帧目标。 */
  float Ch(int i) const
  {
    if (i < 0 || i >= kRcChannelNum) return 0.0f;
    if (!snap_.online) return 0.0f;
    return snap_.ch[i];
  }

  int Sw(int i) const { return (i >= 0 && i < 2) ? snap_.sw[i] : 0; }

  bool Online() const { return snap_.online; }
  bool Seen() const { return snap_.seen; }
  /* 本周期是否刚掉线。 */
  bool JustLost() const { return just_lost_; }

  const RcSnapshot& Snapshot() const { return snap_; }

 private:
  /* 必须与 xrobot.yaml 的 topic_name 一致。 */
  static constexpr const char* kTopicName = "/remote";

  Module::Remote::DT7::sRemoteInfo last_{};
  LibXR::SPSCQueue<CheckedDt7Data>* q_ = nullptr;
  LibXR::SPSCQueue<CheckedEt08aData>* et_queue_ = nullptr;
  /* QueuedSubscriber 是普通类，不带类型模板参数。 */
  LibXR::Topic::QueuedSubscriber* sub_ = nullptr;
  LibXR::MillisecondTimestamp last_rx_{};
  uint32_t last_sequence_ = 0u;
  RcSnapshot snap_{};
  bool just_lost_ = false;
};

}  // drv 命名空间结束。

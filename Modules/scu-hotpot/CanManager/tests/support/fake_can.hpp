#pragma once

#include <array>
#include <cstddef>
#include <cstring>
#include <vector>

#include "can.hpp"

/// 假 CAN / FDCAN 外设 / Fake CAN and FDCAN peripherals
///
/// 继承 LibXR 的抽象基类，因此接收分发走的是 `src/driver/can.cpp` 里真实的订阅链
/// 与过滤器求值逻辑，而不是另写一份模拟——被测的正是那条路径。
namespace FakeCan
{

/// 被捕获的一帧 / One captured frame
struct CapturedFrame
{
  uint32_t id = 0;
  LibXR::CAN::Type type = LibXR::CAN::Type::STANDARD;
  std::size_t len = 0;
  std::array<std::byte, 64> data{};
  bool is_fd = false;

  /// 取第 index 个数据字节 / Byte at index
  unsigned ByteAt(std::size_t index) const
  {
    return static_cast<unsigned>(data[index]);
  }
};

/// 假外设共用行为 / Shared fake-peripheral behaviour
class Recorder
{
 public:
  /// 已捕获的发送帧 / Captured transmitted frames
  std::vector<CapturedFrame> sent;

  /// AddMessage 的返回值，可编程为 FULL 以测试发送失败路径
  LibXR::ErrorCode add_message_result = LibXR::ErrorCode::OK;

  /// GetErrorState 返回的状态，可编程以测试 bus-off 门控
  LibXR::CAN::ErrorState error_state{};

  /// GetErrorState 是否报告成功 / Whether GetErrorState reports success
  bool error_state_supported = true;

  void Clear() { sent.clear(); }

  /// 最近一帧 / Most recent frame
  const CapturedFrame& Last() const { return sent.back(); }

 protected:
  LibXR::ErrorCode Record(uint32_t id, LibXR::CAN::Type type, const uint8_t* payload,
                          std::size_t len, bool is_fd)
  {
    if (add_message_result != LibXR::ErrorCode::OK)
    {
      return add_message_result;
    }

    CapturedFrame frame;
    frame.id = id;
    frame.type = type;
    frame.len = len;
    frame.is_fd = is_fd;
    if (len > 0u)
    {
      std::memcpy(frame.data.data(), payload, len);
    }
    sent.push_back(frame);
    return LibXR::ErrorCode::OK;
  }
};

/// 仅支持经典帧的假外设 / Fake classic-only peripheral
class FakeClassicCan : public LibXR::CAN, public Recorder
{
 public:
  LibXR::ErrorCode SetConfig(const LibXR::CAN::Configuration&) override
  {
    return LibXR::ErrorCode::OK;
  }

  uint32_t GetClockFreq() const override { return 80000000u; }

  LibXR::ErrorCode AddMessage(const ClassicPack& pack) override
  {
    return Record(pack.id, pack.type, pack.data, pack.dlc, false);
  }

  LibXR::ErrorCode GetErrorState(LibXR::CAN::ErrorState& state) const override
  {
    if (!error_state_supported)
    {
      return LibXR::ErrorCode::NOT_SUPPORT;
    }
    state = error_state;
    return LibXR::ErrorCode::OK;
  }

  /// 主动派发一帧经典帧 / Dispatch a classic frame into the subscriber chain
  void InjectClassic(uint32_t id, LibXR::CAN::Type type, const std::byte* payload,
                     std::size_t len, bool in_isr = true)
  {
    ClassicPack pack{};
    pack.id = id;
    pack.type = type;
    pack.dlc = static_cast<uint8_t>(len);
    if (len > 0u)
    {
      std::memcpy(pack.data, payload, len);
    }
    OnMessage(pack, in_isr);
  }

  /// 派发一个错误帧 / Dispatch an error frame
  void InjectError(LibXR::CAN::ErrorID error_id, bool in_isr = true)
  {
    ClassicPack pack{};
    pack.id = LibXR::CAN::FromErrorID(error_id);
    pack.type = LibXR::CAN::Type::ERROR;
    pack.dlc = 0u;
    OnMessage(pack, in_isr);
  }
};

/// 支持 CAN FD 的假外设 / Fake FD-capable peripheral
class FakeFdCan : public LibXR::FDCAN, public Recorder
{
 public:
  LibXR::ErrorCode SetConfig(const LibXR::CAN::Configuration&) override
  {
    return LibXR::ErrorCode::OK;
  }

  LibXR::ErrorCode SetConfig(const LibXR::FDCAN::Configuration&) override
  {
    return LibXR::ErrorCode::OK;
  }

  uint32_t GetClockFreq() const override { return 80000000u; }

  LibXR::ErrorCode AddMessage(const ClassicPack& pack) override
  {
    return Record(pack.id, pack.type, pack.data, pack.dlc, false);
  }

  LibXR::ErrorCode AddMessage(const FDPack& pack) override
  {
    return Record(pack.id, pack.type, pack.data, pack.len, true);
  }

  LibXR::ErrorCode GetErrorState(LibXR::CAN::ErrorState& state) const override
  {
    if (!error_state_supported)
    {
      return LibXR::ErrorCode::NOT_SUPPORT;
    }
    state = error_state;
    return LibXR::ErrorCode::OK;
  }

  void InjectClassic(uint32_t id, LibXR::CAN::Type type, const std::byte* payload,
                     std::size_t len, bool in_isr = true)
  {
    ClassicPack pack{};
    pack.id = id;
    pack.type = type;
    pack.dlc = static_cast<uint8_t>(len);
    if (len > 0u)
    {
      std::memcpy(pack.data, payload, len);
    }
    OnMessage(pack, in_isr);
  }

  /// 主动派发一帧 FD 帧 / Dispatch an FD frame into the FD subscriber chain
  void InjectFd(uint32_t id, LibXR::CAN::Type type, const std::byte* payload,
                std::size_t len, bool in_isr = true)
  {
    FDPack pack{};
    pack.id = id;
    pack.type = type;
    pack.len = static_cast<uint8_t>(len);
    if (len > 0u)
    {
      std::memcpy(pack.data, payload, len);
    }
    OnMessage(pack, in_isr);
  }

  void InjectError(LibXR::CAN::ErrorID error_id, bool in_isr = true)
  {
    ClassicPack pack{};
    pack.id = LibXR::CAN::FromErrorID(error_id);
    pack.type = LibXR::CAN::Type::ERROR;
    pack.dlc = 0u;
    OnMessage(pack, in_isr);
  }
};

}  // namespace FakeCan

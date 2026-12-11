#pragma once

#include <array>
#include <cstddef>
#include <cstring>
#include <optional>
#include <vector>

#include "CanBusDevice.hpp"

/// 测试用设备桩 / Device stub for tests
namespace TestSupport
{

/// 一次接收回调的记录 / One recorded receive callback
struct RxRecord
{
  uint32_t id = 0;
  LibXR::CAN::Type type = LibXR::CAN::Type::STANDARD;
  std::vector<std::byte> data;

  unsigned ByteAt(std::size_t index) const
  {
    return static_cast<unsigned>(data[index]);
  }
};

/// 可配置发送声明与接收过滤器，并记录每次 OnRxFrame 调用。
class TestDevice : public Module::CanManager::CanBusDevice
{
 public:
  explicit TestDevice(
      const Module::CanManager::TxSpec& spec,
      std::optional<Module::CanManager::FilterConfig> filter = std::nullopt)
      : CanBusDevice(spec), filter_(filter)
  {
  }

  std::optional<Module::CanManager::FilterConfig> GetRxFilter() const override
  {
    return filter_;
  }

  void OnRxFrame(uint32_t id, LibXR::CAN::Type type, const std::byte* data,
                 std::size_t len) override
  {
    RxRecord record;
    record.id = id;
    record.type = type;
    record.data.assign(data, data + len);
    rx_records.push_back(std::move(record));
  }

  /// 已记录的接收回调 / Recorded receive callbacks
  std::vector<RxRecord> rx_records;

 private:
  std::optional<Module::CanManager::FilterConfig> filter_;
};

/// 构造发送声明的便捷函数 / Convenience builder for a transmit declaration
inline Module::CanManager::TxSpec MakeTxSpec(
    uint32_t id, std::size_t offset, std::size_t length, uint32_t timeout_ms,
    LibXR::CAN::Type type = LibXR::CAN::Type::STANDARD,
    wire::Endian endian = wire::Endian::Big,
    std::size_t min_frame_length = 0u)
{
  return Module::CanManager::TxSpec{id,     type,       offset,
                                    length, endian,     timeout_ms,
                                    min_frame_length};
}

/// 定长载荷命令，用于把任意字节写进命令槽 / Fixed-length payload command
template <std::size_t N>
struct RawCommand
{
  std::array<std::byte, N> bytes{};


};

static_assert(wire::FixedSize<RawCommand<2>>);
static_assert(wire::FixedSize<RawCommand<8>>);
static_assert(wire::FixedSize<RawCommand<64>>);

}  // namespace TestSupport

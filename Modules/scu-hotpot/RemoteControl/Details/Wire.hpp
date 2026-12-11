#pragma once

#include "wire/bits.hpp"

namespace Module::Remote::Wire
{
struct DT7Tail
{
  std::array<std::int16_t, 3> mouse;
  std::array<std::uint8_t, 2> buttons;
  std::uint16_t keyboard, wheel;
};
struct DT7Frame
{
  std::array<std::uint16_t, 4> channels;
  std::array<std::uint8_t, 2> switches;
  DT7Tail tail;
};
struct ET08AFrame
{
  std::uint8_t header;
  std::array<std::uint16_t, 16> channels;
  std::uint8_t status, end;
};
} // namespace Module::Remote::Wire

template <> struct wire::Codec<Module::Remote::Wire::DT7Frame>
{
  using Frame = Module::Remote::Wire::DT7Frame;
  static constexpr std::size_t MinEncodedSize = 18, MaxEncodedSize = 18;
  static constexpr wire::Result Encode(const Frame& value, std::span<std::byte> output, wire::Endian) noexcept
  {
    if (output.size() < 18) return {wire::Status::OutputTooSmall, 0};
    for (std::size_t i = 0; i < 4; ++i)
    {
      const auto result = wire::WriteBits(output, i * 11, 11, value.channels[i]);
      if (!result) return {result.status, 0};
    }
    for (std::size_t i = 0; i < 2; ++i)
    {
      const auto result = wire::WriteBits(output, 44 + i * 2, 2, value.switches[i]);
      if (!result) return {result.status, 0};
    }
    const auto tail = wire::Codec<Module::Remote::Wire::DT7Tail>::Encode(value.tail, output.subspan(6, 12), wire::Endian::Little);
    return tail ? wire::Result{wire::Status::Ok, 18} : wire::Result{tail.status, 0};
  }
  static constexpr wire::Result Decode(std::span<const std::byte> input, Frame& value, wire::Endian) noexcept
  {
    if (input.size() != 18) return {wire::Status::InvalidLength, 0};
    for (std::size_t i = 0; i < 4; ++i)
    {
      std::uint64_t bits{};
      const auto result = wire::ReadBits(input, i * 11, 11, bits);
      if (!result) return {result.status, 0};
      value.channels[i] = static_cast<std::uint16_t>(bits);
    }
    for (std::size_t i = 0; i < 2; ++i)
    {
      std::uint64_t bits{};
      const auto result = wire::ReadBits(input, 44 + i * 2, 2, bits);
      if (!result) return {result.status, 0};
      value.switches[i] = static_cast<std::uint8_t>(bits);
    }
    const auto tail = wire::Codec<Module::Remote::Wire::DT7Tail>::Decode(input.subspan(6, 12), value.tail, wire::Endian::Little);
    return tail ? wire::Result{wire::Status::Ok, 18} : wire::Result{tail.status, 0};
  }
};

template <> struct wire::Codec<Module::Remote::Wire::ET08AFrame>
{
  using Frame = Module::Remote::Wire::ET08AFrame;
  static constexpr std::size_t MinEncodedSize = 25, MaxEncodedSize = 25;
  static constexpr wire::Result Encode(const Frame& value, std::span<std::byte> output, wire::Endian) noexcept
  {
    if (output.size() < 25) return {wire::Status::OutputTooSmall, 0};
    output[0] = std::byte{value.header};
    for (std::size_t i = 0; i < 16; ++i)
    {
      const auto result = wire::WriteBits(output, 8 + i * 11, 11, value.channels[i]);
      if (!result) return {result.status, 0};
    }
    output[23] = std::byte{value.status};
    output[24] = std::byte{value.end};
    return {wire::Status::Ok, 25};
  }
  static constexpr wire::Result Decode(std::span<const std::byte> input, Frame& value, wire::Endian) noexcept
  {
    if (input.size() != 25) return {wire::Status::InvalidLength, 0};
    value.header = std::to_integer<std::uint8_t>(input[0]);
    for (std::size_t i = 0; i < 16; ++i)
    {
      std::uint64_t bits{};
      const auto result = wire::ReadBits(input, 8 + i * 11, 11, bits);
      if (!result) return {result.status, 0};
      value.channels[i] = static_cast<std::uint16_t>(bits);
    }
    value.status = std::to_integer<std::uint8_t>(input[23]);
    value.end = std::to_integer<std::uint8_t>(input[24]);
    return {wire::Status::Ok, 25};
  }
};

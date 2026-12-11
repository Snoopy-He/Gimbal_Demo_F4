#pragma once
#include "wire/bits.hpp"
namespace BMI088Wire
{
using Axes = std::array<std::int16_t, 3>;
struct Temperature { std::int16_t raw; };
}
template <> struct wire::Codec<BMI088Wire::Temperature>
{
  static constexpr std::size_t MinEncodedSize = 2, MaxEncodedSize = 2;
  static constexpr wire::Result Encode(const BMI088Wire::Temperature& value,
      std::span<std::byte> output, wire::Endian) noexcept
  {
    if (output.size() < 2) return {wire::Status::OutputTooSmall, 0};
    if (value.raw < -1024 || value.raw > 1023) return {};
    output[0] = output[1] = std::byte{};
    const auto bits = static_cast<std::uint16_t>(value.raw) & 0x7ffu;
    const auto result = wire::WriteBits(output, 0, 11, bits, wire::BitOrder::Msb0);
    return result ? wire::Result{wire::Status::Ok, 2} : wire::Result{result.status, 0};
  }
  static constexpr wire::Result Decode(std::span<const std::byte> input,
      BMI088Wire::Temperature& value, wire::Endian) noexcept
  {
    if (input.size() != 2) return {wire::Status::InvalidLength, 0};
    std::uint64_t bits{};
    std::int64_t raw{};
    const auto result = wire::ReadBits(input, 0, 11, bits, wire::BitOrder::Msb0);
    if (!result) return {result.status, 0};
    if (!wire::SignExtend(bits, 11, raw)) return {};
    value.raw = static_cast<std::int16_t>(raw);
    return {wire::Status::Ok, 2};
  }
};
static_assert(wire::EncodedSize<BMI088Wire::Axes> == 6);

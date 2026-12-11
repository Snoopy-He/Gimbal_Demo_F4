#pragma once

#include "wire/bits.hpp"

namespace DMWire
{
struct MitCommand
{
  std::uint16_t position_uint, velocity_uint, kp_uint, kd_uint, torque_uint;
};
struct CurrentCommand { std::int16_t current_raw; };
struct PositionVelocityCommand { float position_rad, velocity_rad_per_sec; };
struct ModeCommand
{
  static constexpr std::uint8_t ENABLE_CODE = 0xfc, DISABLE_CODE = 0xfd, CLEAR_ERROR_CODE = 0xfb;
  std::uint8_t code;
};
struct NativeFeedback
{
  std::uint16_t motor_id, status, position_uint, velocity_uint, torque_uint,
      mos_temperature, rotor_temperature;
};
struct OneToFourFeedback
{
  std::uint16_t position;
  std::int16_t velocity_centi_rpm, torque_raw;
  std::uint8_t temperature, error_code;
};
} // namespace DMWire

template <> struct wire::Codec<DMWire::MitCommand>
{
  static constexpr std::size_t MinEncodedSize = 8, MaxEncodedSize = 8;
  static constexpr wire::Result Encode(const DMWire::MitCommand& value,
      std::span<std::byte> output, wire::Endian) noexcept
  {
    if (output.size() < 8) return {wire::Status::OutputTooSmall, 0};
    const std::array fields{value.position_uint, value.velocity_uint, value.kp_uint, value.kd_uint, value.torque_uint};
    std::size_t offset = 0;
    for (std::size_t i = 0; i < fields.size(); ++i)
    {
      const auto width = i == 0 ? 16 : 12;
      const auto result = wire::WriteBits(output, offset, width, fields[i], wire::BitOrder::Msb0);
      if (!result) return {result.status, 0};
      offset += width;
    }
    return {wire::Status::Ok, 8};
  }
  static constexpr wire::Result Decode(std::span<const std::byte> input,
      DMWire::MitCommand& value, wire::Endian) noexcept
  {
    if (input.size() != 8) return {wire::Status::InvalidLength, 0};
    const std::array fields{&value.position_uint, &value.velocity_uint, &value.kp_uint, &value.kd_uint, &value.torque_uint};
    std::size_t offset = 0;
    for (std::size_t i = 0; i < fields.size(); ++i)
    {
      const auto width = i == 0 ? 16 : 12;
      std::uint64_t bits{};
      const auto result = wire::ReadBits(input, offset, width, bits, wire::BitOrder::Msb0);
      if (!result) return {result.status, 0};
      *fields[i] = static_cast<std::uint16_t>(bits);
      offset += width;
    }
    return {wire::Status::Ok, 8};
  }
};

template <> struct wire::Codec<DMWire::NativeFeedback>
{
  static constexpr std::size_t MinEncodedSize = 8, MaxEncodedSize = 8;
  static constexpr wire::Result Encode(const DMWire::NativeFeedback& value,
      std::span<std::byte> output, wire::Endian) noexcept
  {
    if (output.size() < 8) return {wire::Status::OutputTooSmall, 0};
    const std::array fields{value.motor_id, value.status, value.position_uint, value.velocity_uint,
        value.torque_uint, value.mos_temperature, value.rotor_temperature};
    constexpr std::array<std::size_t, 7> offsets{4, 0, 8, 24, 36, 48, 56}, widths{4, 4, 16, 12, 12, 8, 8};
    for (std::size_t i = 0; i < fields.size(); ++i)
    {
      const auto result = wire::WriteBits(output, offsets[i], widths[i], fields[i], wire::BitOrder::Msb0);
      if (!result) return {result.status, 0};
    }
    return {wire::Status::Ok, 8};
  }
  static constexpr wire::Result Decode(std::span<const std::byte> input,
      DMWire::NativeFeedback& value, wire::Endian) noexcept
  {
    if (input.size() != 8) return {wire::Status::InvalidLength, 0};
    const std::array fields{&value.motor_id, &value.status, &value.position_uint, &value.velocity_uint,
        &value.torque_uint, &value.mos_temperature, &value.rotor_temperature};
    constexpr std::array<std::size_t, 7> offsets{4, 0, 8, 24, 36, 48, 56}, widths{4, 4, 16, 12, 12, 8, 8};
    for (std::size_t i = 0; i < fields.size(); ++i)
    {
      std::uint64_t bits{};
      const auto result = wire::ReadBits(input, offsets[i], widths[i], bits, wire::BitOrder::Msb0);
      if (!result) return {result.status, 0};
      *fields[i] = static_cast<std::uint16_t>(bits);
    }
    return {wire::Status::Ok, 8};
  }
};

template <> struct wire::Codec<DMWire::ModeCommand>
{
  static constexpr std::size_t MinEncodedSize = 8, MaxEncodedSize = 8;
  static constexpr wire::Result Encode(const DMWire::ModeCommand& value,
      std::span<std::byte> output, wire::Endian) noexcept
  {
    if (output.size() < 8) return {wire::Status::OutputTooSmall, 0};
    for (std::size_t i = 0; i < 7; ++i) output[i] = std::byte{0xff};
    output[7] = std::byte{value.code};
    return {wire::Status::Ok, 8};
  }
  static constexpr wire::Result Decode(std::span<const std::byte> input,
      DMWire::ModeCommand& value, wire::Endian) noexcept
  {
    if (input.size() != 8) return {wire::Status::InvalidLength, 0};
    value.code = std::to_integer<std::uint8_t>(input[7]);
    return {wire::Status::Ok, 8};
  }
};

static_assert(wire::EncodedSize<DMWire::CurrentCommand> == 2);
static_assert(wire::EncodedSize<DMWire::PositionVelocityCommand> == 8);
static_assert(wire::EncodedSize<DMWire::OneToFourFeedback> == 8);

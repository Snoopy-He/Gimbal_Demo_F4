#include <gtest/gtest.h>
#include <algorithm>
#include <cstring>
#include "BMI088.hpp"
#include "Wire.hpp"
#include "support/motor_test_support.hpp"
#include "support/test_clock.hpp"

struct BMI088TestAccess
{
  static void Sample(BMI088& sensor) { sensor.AcquireSample(LibXR::MicrosecondTimestamp(123456)); }
  static float Temperature(const BMI088& sensor) { return sensor.temperature_; }
  static void Ranges(BMI088& sensor, BMI088::AcclRange accel, BMI088::GyroRange gyro)
  { sensor.accel_range_ = accel; sensor.gyro_range_ = gyro; }
};
namespace
{
using Error = LibXR::ErrorCode;
class Pin : public LibXR::GPIO
{
 public:
  bool high = true;
  bool Read() override { return high; }
  void Write(bool value) override { high = value; }
  Error EnableInterrupt() override { return Error::OK; }
  Error DisableInterrupt() override { return Error::OK; }
  Error SetConfig(Configuration) override { return Error::OK; }
};
class Heater : public LibXR::PWM
{
 public:
  Error SetDutyCycle(float) override { return Error::OK; }
  Error SetConfig(Configuration) override { return Error::OK; }
  Error Enable() override { return Error::OK; }
  Error Disable() override { return Error::OK; }
};
class Spi : public LibXR::SPI
{
 public:
  explicit Spi(Pin& accel) : LibXR::SPI({}, {}), accel_(accel) {}
  std::array<std::uint8_t, 6> axes{0x00, 0x80, 0xff, 0x7f, 0x2e, 0xfb};
  std::array<std::uint8_t, 2> temperature{0xff, 0xe0};
  bool fail_gyro{}, fail_accel{};
  Error Transfer(std::size_t, OperationRW&, bool) override { return Error::OK; }
  Error ReadAndWrite(LibXR::RawData, LibXR::ConstRawData, OperationRW&, bool) override { return Error::OK; }
  Error MemWrite(std::uint16_t, LibXR::ConstRawData, OperationRW&, bool) override { return Error::OK; }
  Error MemRead(std::uint16_t reg, LibXR::RawData data, OperationRW&, bool) override
  {
    auto* bytes = static_cast<std::uint8_t*>(data.addr_);
    const bool accel = !accel_.high;
    std::fill_n(bytes, data.size_, 0xee);
    if (reg == 0)
    {
      bytes[accel ? 1 : 0] = accel ? 0x1e : 0x0f;
      return Error::OK;
    }
    EXPECT_EQ(reg, accel ? 0x12 : 0x02);
    EXPECT_EQ(data.size_, accel ? 19u : 6u);
    if ((accel && fail_accel) || (!accel && fail_gyro)) return Error::BUSY;
    std::copy(axes.begin(), axes.end(), bytes + (accel ? 1 : 0));
    if (accel) std::copy(temperature.begin(), temperature.end(), bytes + 17);
    return Error::OK;
  }
  Error SetConfig(Configuration) override { return Error::OK; }
  std::uint32_t GetMaxBusSpeed() const override { return 1000000; }
  Prescaler GetMaxPrescaler() const override { return Prescaler::DIV_256; }
 private:
  Pin& accel_;
};

TEST(BMI088Codec, IndependentSignedTemperatureAndAxes)
{
  const std::array<std::array<std::byte, 2>, 4> vectors{{
      {std::byte{0}, std::byte{0}}, {std::byte{0x7f}, std::byte{0xe0}},
      {std::byte{0x80}, std::byte{0}}, {std::byte{0xff}, std::byte{0xe0}}}};
  const std::array<std::int16_t, 4> values{0, 1023, -1024, -1};
  for (std::size_t i = 0; i < values.size(); ++i)
  {
    BMI088Wire::Temperature decoded{};
    ASSERT_TRUE(wire::Decode(vectors[i], decoded));
    EXPECT_EQ(decoded.raw, values[i]);
    std::array<std::byte, 3> encoded{std::byte{0xaa}, std::byte{0xaa}, std::byte{0xaa}};
    ASSERT_TRUE(wire::Encode(BMI088Wire::Temperature{values[i]}, encoded));
    EXPECT_EQ(encoded[0], vectors[i][0]);
    EXPECT_EQ(encoded[1], vectors[i][1]);
    EXPECT_EQ(encoded[2], std::byte{0xaa});
  }
  std::array<std::byte, 2> bytes{std::byte{0xaa}, std::byte{0xaa}};
  const auto original = bytes;
  EXPECT_FALSE(wire::Encode(BMI088Wire::Temperature{1024}, bytes));
  EXPECT_FALSE(wire::Encode(BMI088Wire::Temperature{-1025}, bytes));
  EXPECT_EQ(bytes, original);
}

TEST(BMI088Acquisition, RegisterOffsetsRotationRangesZeroAndFailedReads)
{
  TestClock::Set(1000);
  TestClock::SetAutoAdvance(1);
  Pin accel, gyro, interrupt;
  Spi spi(accel);
  Heater heater;
  using Vector = Eigen::Matrix<float, 3, 1>;
  TestSupport::TopicSpy<Vector> acc_spy("/bmi/test/acc"), gyro_spy("/bmi/test/gyro");
  BMI088 sensor(spi, accel, gyro, interrupt, heater, BMI088::GyroFreq::GYRO_2000HZ_BW532HZ,
      BMI088::AcclFreq::ACCL_1600HZ, BMI088::GyroRange::DEG_2000DPS,
      BMI088::AcclRange::ACCL_6G, {0, 0, 0, 1}, {}, "/bmi/test/gyro", "/bmi/test/acc");
  BMI088TestAccess::Sample(sensor);
  ASSERT_EQ(acc_spy.Count(), 1u);
  ASSERT_EQ(gyro_spy.Count(), 1u);
  EXPECT_NEAR(acc_spy.Last()[0], 32768.0f / 5460, 1e-5f);
  EXPECT_NEAR(acc_spy.Last()[1], -32767.0f / 5460, 1e-5f);
  EXPECT_NEAR(acc_spy.Last()[2], -1234.0f / 5460, 1e-5f);
  EXPECT_NEAR(gyro_spy.Last()[0], 32768.0f / 16.384f * BMI088::M_DEG2RAD_MULT, 1e-4f);
  EXPECT_NEAR(BMI088TestAccess::Temperature(sensor), 22.875f, 1e-5f);
  spi.fail_gyro = true;
  BMI088TestAccess::Sample(sensor);
  EXPECT_EQ(acc_spy.Count(), 1u);
  EXPECT_EQ(gyro_spy.Count(), 1u);
  spi.fail_gyro = false;
  spi.fail_accel = true;
  BMI088TestAccess::Sample(sensor);
  EXPECT_EQ(acc_spy.Count(), 1u);
  EXPECT_EQ(gyro_spy.Count(), 1u);
  spi.fail_accel = false;
  spi.axes.fill(0);
  BMI088TestAccess::Sample(sensor);
  ASSERT_EQ(gyro_spy.Count(), 2u);
  EXPECT_EQ(gyro_spy.Last().squaredNorm(), 0);
  // Preserve the existing accelerometer all-zero policy.
  EXPECT_NEAR(acc_spy.Last()[0], 32768.0f / 5460, 1e-5f);
  for (const auto range : {BMI088::AcclRange::ACCL_3G, BMI088::AcclRange::ACCL_6G,
                           BMI088::AcclRange::ACCL_12G, BMI088::AcclRange::ACCL_24G})
  {
    BMI088TestAccess::Ranges(sensor, range, BMI088::GyroRange::DEG_125DPS);
    EXPECT_GT(sensor.GetAcclLSB(), 0);
    EXPECT_NEAR(sensor.GetGyroLSB(), 1.0f / 262.144f, 1e-8f);
  }
}
} // namespace

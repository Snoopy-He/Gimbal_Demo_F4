#include "BMI088.hpp"
#include "Wire.hpp"

#include "gpio.hpp"
#include "message.hpp"
#include "pid.hpp"
#include "pwm.hpp"
#include "spi.hpp"
#include "transform.hpp"

constexpr uint8_t BMI088_REG_ACCL_CHIP_ID = (0x00);
constexpr uint8_t BMI088_REG_ACCL_ERR = (0x02);
constexpr uint8_t BMI088_REG_ACCL_STATUS = (0x03);
constexpr uint8_t BMI088_REG_ACCL_X_LSB = (0x12);
constexpr uint8_t BMI088_REG_ACCL_X_MSB = (0x13);
constexpr uint8_t BMI088_REG_ACCL_Y_LSB = (0x14);
constexpr uint8_t BMI088_REG_ACCL_Y_MSB = (0x15);
constexpr uint8_t BMI088_REG_ACCL_Z_LSB = (0x16);
constexpr uint8_t BMI088_REG_ACCL_Z_MSB = (0x17);
constexpr uint8_t BMI088_REG_ACCL_SENSORTIME_0 = (0x18);
constexpr uint8_t BMI088_REG_ACCL_SENSORTIME_1 = (0x19);
constexpr uint8_t BMI088_REG_ACCL_SENSORTIME_2 = (0x1A);
constexpr uint8_t BMI088_REG_ACCL_INT_STAT_1 = (0x1D);
constexpr uint8_t BMI088_REG_ACCL_TEMP_MSB = (0x22);
constexpr uint8_t BMI088_REG_ACCL_TEMP_LSB = (0x23);
constexpr uint8_t BMI088_REG_ACCL_CONF = (0x40);
constexpr uint8_t BMI088_REG_ACCL_RANGE = (0x41);
constexpr uint8_t BMI088_REG_ACCL_INT1_IO_CONF = (0x53);
constexpr uint8_t BMI088_REG_ACCL_INT2_IO_CONF = (0x54);
constexpr uint8_t BMI088_REG_ACCL_INT1_INT2_MAP_DATA = (0x58);
constexpr uint8_t BMI088_REG_ACCL_SELF_TEST = (0x6D);
constexpr uint8_t BMI088_REG_ACCL_PWR_CONF = (0x7C);
constexpr uint8_t BMI088_REG_ACCL_PWR_CTRL = (0x7D);
constexpr uint8_t BMI088_REG_ACCL_SOFTRESET = (0x7E);

constexpr uint8_t BMI088_REG_GYRO_CHIP_ID = (0x00);
constexpr uint8_t BMI088_REG_GYRO_X_LSB = (0x02);
constexpr uint8_t BMI088_REG_GYRO_X_MSB = (0x03);
constexpr uint8_t BMI088_REG_GYRO_Y_LSB = (0x04);
constexpr uint8_t BMI088_REG_GYRO_Y_MSB = (0x05);
constexpr uint8_t BMI088_REG_GYRO_Z_LSB = (0x06);
constexpr uint8_t BMI088_REG_GYRO_Z_MSB = (0x07);
constexpr uint8_t BMI088_REG_GYRO_INT_STAT_1 = (0x0A);
constexpr uint8_t BMI088_REG_GYRO_RANGE = (0x0F);
constexpr uint8_t BMI088_REG_GYRO_BANDWIDTH = (0x10);
constexpr uint8_t BMI088_REG_GYRO_LPM1 = (0x11);
constexpr uint8_t BMI088_REG_GYRO_SOFTRESET = (0x14);
constexpr uint8_t BMI088_REG_GYRO_INT_CTRL = (0x15);
constexpr uint8_t BMI088_REG_GYRO_INT3_INT4_IO_CONF = (0x16);
constexpr uint8_t BMI088_REG_GYRO_INT3_INT4_IO_MAP = (0x18);
constexpr uint8_t BMI088_REG_GYRO_SELF_TEST = (0x3C);

constexpr uint8_t BMI088_CHIP_ID_ACCL = (0x1E);
constexpr uint8_t BMI088_CHIP_ID_GYRO = (0x0F);

constexpr uint8_t BMI088_ACCL_RX_BUFF_LEN = (19);
constexpr uint8_t BMI088_GYRO_RX_BUFF_LEN = (6);

void BMI088::Select(Device device)
{
  if (device == Device::ACCELMETER)
  {
    cs_accl_->Write(false);
  }
  else
  {
    cs_gyro_->Write(false);
  }
}

void BMI088::Deselect(Device device)
{
  if (device == Device::ACCELMETER)
  {
    cs_accl_->Write(true);
  }
  else
  {
    cs_gyro_->Write(true);
  }
}

void BMI088::WriteSingle(Device device, uint8_t reg, uint8_t data)
{
  Select(device);
  spi_->MemWrite(reg, data, op_spi_);
  Deselect(device);

  /* For accelmeter, two write operations need at least 2us */
  LibXR::Thread::Sleep(1);
}

uint8_t BMI088::ReadSingle(Device device, uint8_t reg)
{
  Select(device);
  spi_->MemRead(reg, {rw_buffer_, 2}, op_spi_);
  Deselect(device);

  if (device == Device::ACCELMETER)
  {
    return rw_buffer_[1];
  }
  else
  {
    return rw_buffer_[0];
  }
}

LibXR::ErrorCode BMI088::Read(Device device, uint8_t reg, uint8_t len)
{
  Select(device);
  const auto result = spi_->MemRead(reg, {rw_buffer_, len}, op_spi_);
  Deselect(device);
  return result;
}

/**
 * @brief 构造 BMI088 模块
 * @param hw 硬件容器
 * @param app 应用管理器
 * @param freq 陀螺仪频率配置
 * @param accl_freq 加速度计频率配置
 * @param gyro_range 陀螺仪量程配置
 * @param accl_range 加速度计量程配置
 * @param rotation 坐标旋转四元数
 * @param pid_param 温控 PID 参数
 * @param gyro_topic_name 陀螺仪 Topic 名称
 * @param accl_topic_name 加速度计 Topic 名称
 * @param target_temperature 目标温度
 * @param task_stack_depth 线程栈深
 */
BMI088::BMI088(LibXR::SPI& spi, LibXR::GPIO& cs_accl, LibXR::GPIO& cs_gyro,
               LibXR::GPIO& int_gyro, LibXR::PWM& pwm,
               GyroFreq freq, AcclFreq accl_freq, GyroRange gyro_range,
               AcclRange accl_range, LibXR::Quaternion<float> rotation,
               LibXR::PID<float>::Param pid_param, const char* gyro_topic_name,
               const char* accl_topic_name, float target_temperature,
               size_t task_stack_depth)
    : gyro_range_(gyro_range),
      accel_range_(accl_range),
      gyro_freq_(freq),
      accl_freq_(accl_freq),
      target_temperature_(target_temperature),
      topic_gyro_(LibXR::Topic::CreateTopic<decltype(gyro_data_)>(gyro_topic_name)),
      topic_accl_(LibXR::Topic::CreateTopic<decltype(accl_data_)>(accl_topic_name)),
      cs_accl_(&cs_accl),
      cs_gyro_(&cs_gyro),
      int_gyro_(&int_gyro),
      spi_(&spi),
      pwm_(&pwm),
      rotation_(std::move(rotation)),
      pid_heat_(pid_param),
      op_spi_(sem_spi_)
{
  int_gyro_->DisableInterrupt();

  auto gyro_int_cb = LibXR::GPIO::Callback::Create(
      [](bool in_isr, BMI088* bmi088)
      {
        auto timestamp = LibXR::Timebase::GetMicroseconds();
        bmi088->dt_gyro_ = timestamp - bmi088->last_gyro_int_time_;
        bmi088->last_gyro_int_time_ = timestamp;
        bmi088->sample_timestamp_ = timestamp;

        bmi088->new_data_.PostFromCallback(in_isr);
      },
      this);

  int_gyro_->SetConfig({.direction = LibXR::GPIO::Direction::FALL_INTERRUPT,
                        .pull = LibXR::GPIO::Pull::NONE});

  int_gyro_->RegisterCallback(gyro_int_cb);

  while (!Init())
  {
    XR_LOG_ERROR("BMI088: Init failed. Try again.");
    LibXR::Thread::Sleep(100);
  }

  XR_LOG_PASS("BMI088: Init succeeded.");

  thread_.Create(this, ThreadFunc, "bmi088_thread", task_stack_depth,
                 LibXR::Thread::Priority::REALTIME);

  void (*temp_ctrl_func)(BMI088*) = [](BMI088* bmi088)
  { bmi088->ControlTemperature(0.05f); };

  auto temp_ctrl_task = LibXR::Timer::CreateTask(temp_ctrl_func, this, 50);

  LibXR::Timer::Add(temp_ctrl_task);
  LibXR::Timer::Start(temp_ctrl_task);
}

/**
 * @brief 初始化 BMI088
 * @return bool 初始化成功返回 true
 */
bool BMI088::Init()
{
  WriteSingle(Device::ACCELMETER, BMI088_REG_ACCL_SOFTRESET, 0xB6);
  WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_SOFTRESET, 0xB6);

  LibXR::Thread::Sleep(30);

  /* Need to read chip id twice */
  ReadSingle(Device::ACCELMETER, BMI088_REG_ACCL_CHIP_ID);
  ReadSingle(Device::GYROSCOPE, BMI088_REG_GYRO_CHIP_ID);

  auto accl_id = ReadSingle(Device::ACCELMETER, BMI088_REG_ACCL_CHIP_ID);
  auto gyro_id = ReadSingle(Device::GYROSCOPE, BMI088_REG_GYRO_CHIP_ID);

  if (accl_id != BMI088_CHIP_ID_ACCL)
  {
    return false;
  }
  if (gyro_id != BMI088_CHIP_ID_GYRO)
  {
    return false;
  }

  /* Accl init. */
  /* Filter setting: OSR4. */
  WriteSingle(Device::ACCELMETER, BMI088_REG_ACCL_CONF,
              0x80 | static_cast<uint8_t>(accl_freq_));

  /* 0x00: +-3G. 0x01: +-6G. 0x02: +-12G. 0x03: +-24G. */
  WriteSingle(Device::ACCELMETER, BMI088_REG_ACCL_RANGE,
              static_cast<uint8_t>(accel_range_));

  /* Turn on accl. Now we can read data. */
  WriteSingle(Device::ACCELMETER, BMI088_REG_ACCL_PWR_CTRL, 0x04);
  LibXR::Thread::Sleep(50);

  /* Gyro init. */
  /* 0x00: +-2000. 0x01: +-1000. 0x02: +-500. 0x03: +-250. 0x04: +-125. */
  WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_RANGE,
              static_cast<uint8_t>(gyro_range_));

  /* ODR: 0x02: 1000Hz. 0x03: 400Hz. 0x06: 200Hz. 0x07: 100Hz. */
  WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_BANDWIDTH,
              static_cast<uint8_t>(gyro_freq_));

  /* INT3 and INT4 as output. Push-pull. Active low. */
  WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_INT3_INT4_IO_CONF, 0x00);

  /* Map data ready interrupt to INT3. */
  WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_INT3_INT4_IO_MAP, 0x01);

  /* Enable new data interrupt. */
  WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_INT_CTRL, 0x80);

  LibXR::Thread::Sleep(50);
  int_gyro_->EnableInterrupt();

  return true;
}

/**
 * @brief 监控回调
 */
void BMI088::OnMonitor(void)
{
  if (std::isinf(gyro_data_.x()) || std::isinf(gyro_data_.y()) ||
      std::isinf(gyro_data_.z()) || std::isinf(accl_data_.x()) ||
      std::isinf(accl_data_.y()) || std::isinf(accl_data_.z()) ||
      std::isnan(gyro_data_.x()) || std::isnan(gyro_data_.y()) ||
      std::isnan(gyro_data_.z()) || std::isnan(accl_data_.x()) ||
      std::isnan(accl_data_.y()) || std::isnan(accl_data_.z()))
  {
    XR_LOG_WARN("BMI088: NaN data detected. gyro: %f %f %f, accl: %f %f %f",
                gyro_data_.x(), gyro_data_.y(), gyro_data_.z(), accl_data_.x(),
                accl_data_.y(), accl_data_.z());
  }

  float ideal_gyro_dt = 0.0f;
  switch (gyro_freq_)
  {
    case GyroFreq::GYRO_2000HZ_BW532HZ:
    case GyroFreq::GYRO_2000HZ_BW230HZ:
      ideal_gyro_dt = 0.0005f;
      break;
    case GyroFreq::GYRO_1000HZ_BW116HZ:
      ideal_gyro_dt = 0.001f;
      break;
    case GyroFreq::GYRO_400HZ_BW46HZ:
      ideal_gyro_dt = 0.0025f;
      break;
    case GyroFreq::GYRO_200HZ_BW23HZ:
    case GyroFreq::GYRO_200HZ_BW64HZ:
      ideal_gyro_dt = 0.005f;
      break;
    case GyroFreq::GYRO_100HZ_BW12HZ:
    case GyroFreq::GYRO_100HZ_BW32HZ:
      ideal_gyro_dt = 0.01f;
      break;
  }

  /* Use other timer as HAL timebase (Because the priority of SysTick is
lowest) and set the priority to the highest to avoid this issue */
  if (std::fabs(ideal_gyro_dt - dt_gyro_.ToSecondf()) > 0.0003f)
  {
    XR_LOG_WARN("BMI088 Frequency Error: %6f", dt_gyro_.ToSecondf());
  }
}

/**
 * @brief 采集线程函数
 * @param bmi088 模块实例
 */
void BMI088::ThreadFunc(BMI088* bmi088)
{
  /* Start PWM */
  bmi088->pwm_->SetConfig({30000});
  bmi088->pwm_->SetDutyCycle(0);
  bmi088->pwm_->Enable();

  while (true)
  {
    if (bmi088->new_data_.Wait(50) == LibXR::ErrorCode::OK)
    {
      bmi088->AcquireSample(bmi088->sample_timestamp_);
    }
    else
    {
      XR_LOG_WARN("BMI088 wait timeout.");
    }
  }
}

void BMI088::AcquireSample(LibXR::MicrosecondTimestamp sample_timestamp)
{
  if (RecvGyro() != LibXR::ErrorCode::OK)
  {
    XR_LOG_WARN("BMI088 gyro read failed; sample skipped");
    return;
  }
  ParseGyroData();
  if (RecvAccel() != LibXR::ErrorCode::OK)
  {
    XR_LOG_WARN("BMI088 accel read failed; sample skipped");
    return;
  }
  ParseAccelData();
  topic_accl_.Publish(accl_data_, sample_timestamp);
  topic_gyro_.Publish(gyro_data_, sample_timestamp);
}

/**
 * @brief 温度控制函数
 * @param dt 控制周期（s）
 */
void BMI088::ControlTemperature(float dt)
{
  auto duty_cycle = pid_heat_.Calculate(target_temperature_, temperature_, dt);
  pwm_->SetDutyCycle(duty_cycle);
}

LibXR::ErrorCode BMI088::RecvAccel(void)
{
  return Read(Device::ACCELMETER, BMI088_REG_ACCL_X_LSB, BMI088_ACCL_RX_BUFF_LEN);
}

LibXR::ErrorCode BMI088::RecvGyro(void)
{
  return Read(Device::GYROSCOPE, BMI088_REG_GYRO_X_LSB, BMI088_GYRO_RX_BUFF_LEN);
}

float BMI088::GetAcclLSB(void)
{
  switch (accel_range_)
  {
    case AcclRange::ACCL_24G:
      return 1.0 / 1365.0;

    case AcclRange::ACCL_12G:
      return 1.0 / 2730.0;

    case AcclRange::ACCL_6G:
      return 1.0 / 5460.0;

    case AcclRange::ACCL_3G:
      return 1.0 / 10920.0;
  }
  // 默认返回最常用的量程
  return 1.0 / 5460.0;
}

void BMI088::ParseAccelData(void)
{
  BMI088Wire::Axes raw_int16{};
  std::array<float, 3> raw;

  float range = GetAcclLSB();

  const auto input = std::as_bytes(std::span(rw_buffer_));
  // Acceleration starts after the SPI dummy byte; temperature is at registers 0x22/0x23.
  if (!wire::Decode(input.subspan(1, 6), raw_int16)) return;
  for (int i = 0; i < 3; i++) raw[i] = static_cast<float>(raw_int16[i]) * range;
  BMI088Wire::Temperature temperature{};
  if (!wire::Decode(input.subspan(17, 2), temperature)) return;
  const auto raw_temp = temperature.raw;

  temperature_ = static_cast<float>(raw_temp) * 0.125f + 23.0f;

  if (raw[0] == 0.0f && raw[1] == 0.0f && raw[2] == 0.0f)
  {
    return;
  }

  accl_data_ = rotation_ * Eigen::Matrix<float, 3, 1>(raw[0], raw[1], raw[2]);
}

float BMI088::GetGyroLSB()
{
  switch (gyro_range_)
  {
    case GyroRange::DEG_2000DPS:
      return 1.0 / 16.384;
    case GyroRange::DEG_1000DPS:
      return 1.0 / 32.768;
    case GyroRange::DEG_500DPS:
      return 1.0 / 65.536;
    case GyroRange::DEG_250DPS:
      return 1.0 / 131.072;
    case GyroRange::DEG_125DPS:
      return 1.0 / 262.144;
  }
  // 默认返回最常用的量程
  return 1.0 / 16.384;
}

void BMI088::ParseGyroData(void)
{
  BMI088Wire::Axes raw_int16{};
  std::array<float, 3> raw;
  float range = GetGyroLSB();

  // Gyroscope reads have no accelerometer dummy byte.
  if (!wire::Decode(std::as_bytes(std::span(rw_buffer_)).first(6), raw_int16)) return;
  for (int i = 0; i < 3; i++)
    raw[i] = static_cast<float>(raw_int16[i]) * range * M_DEG2RAD_MULT;

  if (in_cali_)
  {
    gyro_cali_.data()[0] += raw_int16[0];
    gyro_cali_.data()[1] += raw_int16[1];
    gyro_cali_.data()[2] += raw_int16[2];
    cali_counter_++;
  }

  gyro_data_ = rotation_ * Eigen::Matrix<float, 3, 1>(raw[0], raw[1], raw[2]);
}

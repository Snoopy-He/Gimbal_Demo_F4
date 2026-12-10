#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 博世 BMI088 6 轴惯性测量单元（IMU）的驱动模块 / Driver module for Bosch BMI088 6-axis Inertial Measurement Unit (IMU)
depends: []
=== END MANIFEST === */
// clang-format on

/* Recommended Website for calculate rotation:
  https://www.andre-gaschler.com/rotationconverter/ */

#include "libxr.hpp"
#include "gpio.hpp"
#include "message.hpp"
#include "Middlewares/Third_Party/LibXR/src/utils/pid.hpp"
#include "pwm.hpp"
#include "spi.hpp"

/**
 * @brief BMI088 6 轴 IMU 驱动模块
 * @details 提供 BMI088 初始化、数据采集、温控与 Topic 发布能力。
 */
class BMI088
{
 public:
  enum class Device : uint8_t
  {
    ACCELMETER,
    GYROSCOPE
  };

  enum class GyroRange : uint8_t
  {
    DEG_2000DPS = 0x00,
    DEG_1000DPS = 0x01,
    DEG_500DPS = 0x02,
    DEG_250DPS = 0x03,
    DEG_125DPS = 0x04
  };

  enum class AcclRange : uint8_t
  {
    ACCL_3G = 0x00,
    ACCL_6G = 0x01,
    ACCL_12G = 0x02,
    ACCL_24G = 0x03
  };

  enum class GyroFreq : uint8_t
  {
    GYRO_2000HZ_BW532HZ = 0x00,
    GYRO_2000HZ_BW230HZ = 0x01,
    GYRO_1000HZ_BW116HZ = 0x02,
    GYRO_400HZ_BW46HZ = 0x03,
    GYRO_200HZ_BW23HZ = 0x04,
    GYRO_100HZ_BW12HZ = 0x05,
    GYRO_200HZ_BW64HZ = 0x06,
    GYRO_100HZ_BW32HZ = 0x07,
  };

  enum class AcclFreq : uint8_t
  {
    ACCL_1600HZ = 0x0C,
    ACCL_800HZ = 0x0B,
    ACCL_400HZ = 0x0A,
    ACCL_200HZ = 0x09,
    ACCL_100HZ = 0x08,
    ACCL_50HZ = 0x07,
    ACCL_25HZ = 0x06,
    ACCL_12_5HZ = 0x05
  };

  static constexpr float M_DEG2RAD_MULT = 0.01745329251f;

  void Select(Device device);

  void Deselect(Device device);

  void WriteSingle(Device device, uint8_t reg, uint8_t data);

  uint8_t ReadSingle(Device device, uint8_t reg);

  LibXR::ErrorCode Read(Device device, uint8_t reg, uint8_t len);

  /**
   * @brief 构造 BMI088 模块
   * @param spi SPI interface
   * @param cs_accl Accelerometer chip-select GPIO
   * @param cs_gyro Gyroscope chip-select GPIO
   * @param int_gyro Gyroscope interrupt GPIO
   * @param pwm Heater PWM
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
  BMI088(LibXR::SPI& spi, LibXR::GPIO& cs_accl, LibXR::GPIO& cs_gyro,
         LibXR::GPIO& int_gyro, LibXR::PWM& pwm,
         GyroFreq freq = GyroFreq::GYRO_2000HZ_BW532HZ,
         AcclFreq accl_freq = AcclFreq::ACCL_1600HZ,
         GyroRange gyro_range = GyroRange::DEG_2000DPS,
         AcclRange accl_range = AcclRange::ACCL_24G,
         LibXR::Quaternion<float> rotation = {1.0f, 0.0f, 0.0f, 0.0f},
         LibXR::PID<float>::Param pid_param = {.k = 1.0f, .p = 0.0f, .i = 0.0f,
             .d = 0.0f, .i_limit = 0.0f, .out_limit = 0.0f, .cycle = false},
         const char* gyro_topic_name = "bmi088_gyro",
         const char* accl_topic_name = "bmi088_accl",
         float target_temperature = 45.0f, size_t task_stack_depth = 2048);

  /**
   * @brief 初始化 BMI088
   * @return bool 初始化成功返回 true
   */
  bool Init();

  /**
   * @brief 监控回调
   */
  void OnMonitor(void);
  /**
   * @brief 采集线程函数
   * @param bmi088 模块实例
   */
  static void ThreadFunc(BMI088* bmi088);

  /**
   * @brief 温度控制函数
   * @param dt 控制周期（s）
   */
  void ControlTemperature(float dt);

  LibXR::ErrorCode RecvAccel(void);

  LibXR::ErrorCode RecvGyro(void);

  float GetAcclLSB(void);

  void ParseAccelData(void);

  float GetGyroLSB();

  void ParseGyroData(void);

 private:
  friend struct BMI088TestAccess;
  void AcquireSample(LibXR::MicrosecondTimestamp sample_timestamp);
  static int CommandFunc(BMI088* bmi088, int argc, char** argv);

  GyroRange gyro_range_ = GyroRange::DEG_2000DPS;
  AcclRange accel_range_ = AcclRange::ACCL_24G;
  GyroFreq gyro_freq_ = GyroFreq::GYRO_2000HZ_BW230HZ;
  AcclFreq accl_freq_ = AcclFreq::ACCL_1600HZ;

  bool in_cali_ = false;
  uint32_t cali_counter_ = 0;
  Eigen::Matrix<std::int64_t, 3, 1> gyro_cali_;

  float temperature_ = 0.0f;

  LibXR::MicrosecondTimestamp sample_timestamp_ = 0;
  LibXR::MicrosecondTimestamp last_gyro_int_time_ = 0;
  LibXR::MicrosecondTimestamp::Duration dt_gyro_ = 0;

  float target_temperature_ = 25.0f;

  uint8_t rw_buffer_[20];
  Eigen::Matrix<float, 3, 1> gyro_data_, accl_data_;
  LibXR::Topic topic_gyro_, topic_accl_;
  LibXR::GPIO *cs_accl_, *cs_gyro_, *int_gyro_;
  LibXR::SPI* spi_;
  LibXR::PWM* pwm_;

  LibXR::Quaternion<float> rotation_;

  LibXR::PID<float> pid_heat_;
  LibXR::Semaphore sem_spi_, new_data_;
  LibXR::SPI::OperationRW op_spi_;

  LibXR::Thread thread_;
};

#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 在线 6D VQF 惯性姿态解算模块 / Online 6D VQF inertial attitude module
depends: []
=== END MANIFEST === */
// clang-format on

#include <Eigen/Core>

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "Algorithm/VQF/VQF.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "semaphore.hpp"
#include "spsc_queue.hpp"
#include "thread.hpp"
#include "topic.hpp"

/**
 * @brief `vqf_output` 的 6D IMU 解算结果。
 *
 * 四元数为传感器坐标系到 6D 地球坐标系的标量优先 `[w, x, y, z]`；航向没有
 * 磁参考。加速度是本次 IMU 样本的传感器系值，仅完成 g 到 m/s² 的换算并保留重力。
 */
template <typename Scalar = float>
struct VqfOutput
{
  VQF::Quaternion<Scalar> orientation_6d{};
  VQF::Vector3<Scalar> bias_corrected_angular_velocity_sensor_rad_per_second{};
  VQF::Vector3<Scalar> acceleration_imu_meters_per_second_squared{};
};

// Topic payload constraint for float specialization
static_assert(LibXR::TopicPayload<VqfOutput<float>>);
static_assert(sizeof(VqfOutput<float>) == 10 * sizeof(float));

inline constexpr char VQF_OUTPUT_TOPIC_NAME[] = "vqf_output";

template <typename Scalar = float>
class VQFModule final
{
  struct ImuSample;
  struct Config;

 public:
  using Bmi088Data = Eigen::Matrix<Scalar, 3, 1>;

  VQFModule(const char* accelerometer_topic_name = "bmi088_accl",
            const char* gyroscope_topic_name = "bmi088_gyro",
            const char* output_topic_name = "vqf_output",
            Scalar sampling_period_seconds = Scalar(0.0005),
            VQF::Params<Scalar> vqf_params = {},
            std::size_t input_queue_depth = 16,
            std::size_t task_stack_depth = 4096,
            LibXR::Thread::Priority task_priority = LibXR::Thread::Priority::HIGH,
            bool start_thread = true)
      : config_(ValidateConfig(accelerometer_topic_name, gyroscope_topic_name,
                               output_topic_name, sampling_period_seconds,
                               input_queue_depth, task_stack_depth,
                               task_priority, start_thread)),
        vqf_params_(vqf_params),
        accelerometer_topic_(LibXR::Topic::CreateTopic<Bmi088Data>(
            config_.accelerometer_topic_name)),
        gyroscope_topic_(LibXR::Topic::CreateTopic<Bmi088Data>(
            config_.gyroscope_topic_name)),
        output_topic_(LibXR::Topic::CreateTopic<VqfOutput<Scalar>>(
            config_.output_topic_name)),
        samples_(config_.input_queue_depth),
        accelerometer_callback_(
            LibXR::Topic::Callback::Create(OnAccelerometer, this)),
        gyroscope_callback_(
            LibXR::Topic::Callback::Create(OnGyroscope, this))
  {
    const VQF::SamplingPeriods<Scalar> periods{
        .gyroscope_seconds = config_.sampling_period_seconds,
        .accelerometer_seconds = config_.sampling_period_seconds,
        .magnetometer_seconds = config_.sampling_period_seconds,
    };
    auto created = VQF::Filter<Scalar>::Create(vqf_params_, periods);
    if (!created)
    {
      startup_failed_ = true;
      return;
    }
    filter_.emplace(std::move(*created));

    accelerometer_topic_.RegisterCallback(accelerometer_callback_);
    gyroscope_topic_.RegisterCallback(gyroscope_callback_);
    if (config_.start_thread)
    {
      thread_.Create(this, ThreadEntry, "vqf_module", config_.task_stack_depth,
                     config_.task_priority);
    }
  }

  void OnMonitor() {}

  [[nodiscard]] bool StartupFailed() const noexcept { return startup_failed_; }

  [[nodiscard]] std::size_t DroppedPairCount() const noexcept
  {
    return dropped_pair_count_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] std::size_t AcceptedPairCount() const noexcept
  {
    return accepted_pair_count_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] std::size_t ProcessedSampleCount() const noexcept
  {
    return processed_sample_count_.load(std::memory_order_relaxed);
  }

  bool ProcessOne()
  {
    if (!filter_)
    {
      return false;
    }
    ImuSample sample;
    if (samples_.Pop(sample) != LibXR::ErrorCode::OK)
    {
      return false;
    }
    Process(sample);
    processed_sample_count_.fetch_add(1U, std::memory_order_relaxed);
    return true;
  }

 private:
  struct ImuSample
  {
    std::array<Scalar, 3> gyroscope_rad_per_second{};
    std::array<Scalar, 3> accelerometer_g{};
    LibXR::MicrosecondTimestamp timestamp{};
  };

  struct Config
  {
    const char* accelerometer_topic_name;
    const char* gyroscope_topic_name;
    const char* output_topic_name;
    Scalar sampling_period_seconds;
    std::size_t input_queue_depth;
    std::size_t task_stack_depth;
    LibXR::Thread::Priority task_priority;
    bool start_thread;
  };

  [[nodiscard]] static Config ValidateConfig(
      const char* accelerometer_topic_name, const char* gyroscope_topic_name,
      const char* output_topic_name, Scalar sampling_period_seconds,
      std::size_t input_queue_depth, std::size_t task_stack_depth,
      LibXR::Thread::Priority task_priority, bool start_thread)
  {
    REQUIRE(IsValidTopicName(accelerometer_topic_name));
    REQUIRE(IsValidTopicName(gyroscope_topic_name));
    REQUIRE(IsValidTopicName(output_topic_name));
    REQUIRE(std::isfinite(sampling_period_seconds) &&
            sampling_period_seconds > Scalar(0.0));
    REQUIRE(input_queue_depth > 0U);
    REQUIRE(task_stack_depth > 0U);
    return {accelerometer_topic_name, gyroscope_topic_name, output_topic_name,
            sampling_period_seconds, input_queue_depth, task_stack_depth,
            task_priority, start_thread};
  }

  [[nodiscard]] static bool IsValidTopicName(const char* name) noexcept
  {
    return name != nullptr && name[0] != '\0';
  }

  [[nodiscard]] static bool IsFinite(const Bmi088Data& data) noexcept
  {
    return std::isfinite(data.x()) && std::isfinite(data.y()) &&
           std::isfinite(data.z());
  }

  [[nodiscard]] static std::uint64_t TimestampValue(
      LibXR::MicrosecondTimestamp timestamp) noexcept
  {
    return static_cast<std::uint64_t>(timestamp);
  }

  static void OnAccelerometer(bool in_isr, VQFModule* module,
                              LibXR::MicrosecondTimestamp timestamp,
                              const Bmi088Data& data)
  {
    if (!IsFinite(data))
    {
      module->has_accelerometer_ = false;
      module->has_gyroscope_ = false;
      return;
    }
    module->pending_accelerometer_g_ = {data.x(), data.y(), data.z()};
    module->accelerometer_timestamp_ = timestamp;
    module->has_accelerometer_ = true;
    module->TryEnqueuePair(in_isr);
  }

  static void OnGyroscope(bool in_isr, VQFModule* module,
                          LibXR::MicrosecondTimestamp timestamp,
                          const Bmi088Data& data)
  {
    if (!IsFinite(data))
    {
      module->has_gyroscope_ = false;
      module->has_accelerometer_ = false;
      return;
    }
    module->pending_gyroscope_rad_per_second_ = {data.x(), data.y(), data.z()};
    module->gyroscope_timestamp_ = timestamp;
    module->has_gyroscope_ = true;
    module->TryEnqueuePair(in_isr);
  }

  void TryEnqueuePair(bool in_isr)
  {
    if (!has_accelerometer_ || !has_gyroscope_)
    {
      return;
    }

    const auto accelerometer_timestamp =
        TimestampValue(accelerometer_timestamp_);
    const auto gyroscope_timestamp = TimestampValue(gyroscope_timestamp_);
    if (accelerometer_timestamp != gyroscope_timestamp)
    {
      has_accelerometer_ = false;
      has_gyroscope_ = false;
      return;
    }

    const ImuSample sample{
        .gyroscope_rad_per_second = pending_gyroscope_rad_per_second_,
        .accelerometer_g = pending_accelerometer_g_,
        .timestamp = gyroscope_timestamp_,
    };
    has_accelerometer_ = false;
    has_gyroscope_ = false;
    if (samples_.Push(sample) == LibXR::ErrorCode::OK)
    {
      accepted_pair_count_.fetch_add(1U, std::memory_order_relaxed);
      sample_ready_.PostFromCallback(in_isr);
    }
    else
    {
      dropped_pair_count_.fetch_add(1U, std::memory_order_relaxed);
    }
  }

  static void ThreadEntry(VQFModule* module)
  {
    if (!module->filter_)
    {
      return;
    }

    while (true)
    {
      if (module->sample_ready_.Wait() != LibXR::ErrorCode::OK)
      {
        continue;
      }

      (void)module->ProcessOne();
    }
  }

  void Process(const ImuSample& sample)
  {
    const VQF::GyroscopeSample<Scalar> gyroscope{{
        sample.gyroscope_rad_per_second[0],
        sample.gyroscope_rad_per_second[1],
        sample.gyroscope_rad_per_second[2],
    }};
    const Scalar gravity = static_cast<Scalar>(LibXR::STANDARD_GRAVITY);
    const VQF::AccelerometerSample<Scalar> accelerometer{{
        sample.accelerometer_g[0] * gravity,
        sample.accelerometer_g[1] * gravity,
        sample.accelerometer_g[2] * gravity,
    }};

    filter_->Update(VQF::Imu6Sample<Scalar>{gyroscope, accelerometer});
    VqfOutput<Scalar> output{
        .orientation_6d = filter_->GetOrientation6D(),
        .bias_corrected_angular_velocity_sensor_rad_per_second =
            filter_->GetBiasCorrectedGyroscope(gyroscope),
        .acceleration_imu_meters_per_second_squared =
            accelerometer.meters_per_second_squared,
    };
    output_topic_.Publish(output, sample.timestamp);
  }

  Config config_;
  VQF::Params<Scalar> vqf_params_;
  LibXR::Topic accelerometer_topic_;
  LibXR::Topic gyroscope_topic_;
  LibXR::Topic output_topic_;
  LibXR::SPSCQueue<ImuSample> samples_;
  LibXR::Semaphore sample_ready_;
  LibXR::Topic::Callback accelerometer_callback_;
  LibXR::Topic::Callback gyroscope_callback_;
  LibXR::Thread thread_;
  std::optional<VQF::Filter<Scalar>> filter_;
  std::array<Scalar, 3> pending_accelerometer_g_{};
  std::array<Scalar, 3> pending_gyroscope_rad_per_second_{};
  LibXR::MicrosecondTimestamp accelerometer_timestamp_{};
  LibXR::MicrosecondTimestamp gyroscope_timestamp_{};
  bool has_accelerometer_ = false;
  bool has_gyroscope_ = false;
  bool startup_failed_ = false;
  std::atomic<std::size_t> accepted_pair_count_{0};
  std::atomic<std::size_t> dropped_pair_count_{0};
  std::atomic<std::size_t> processed_sample_count_{0};
};

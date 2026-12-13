// 静止陀螺仪零偏采样；不阻塞控制线程，不存储到 Flash。
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include "config/imu_config.hpp"

namespace drv
{
class ImuZeroCalibration
{
 public:
  enum class State : uint32_t { Collecting = 0, Ready = 1, Timeout = 2 };
  void Update(uint64_t now_us, const float (&gyro)[3], float accel_norm_g, bool accel_fresh)
  {
    if (state_ != State::Collecting) return;
    if (!started_) { started_ = true; start_us_ = now_us; }
    if (now_us - start_us_ >= uint64_t(kImuZeroTimeoutMs) * 1000u)
    { state_ = State::Timeout; ResetWindow(); return; }
    bool valid = accel_fresh && std::isfinite(accel_norm_g) &&
                 accel_norm_g >= kImuZeroAccelMinG && accel_norm_g <= kImuZeroAccelMaxG;
    for (float value : gyro) valid &= std::isfinite(value) && std::abs(value) <= kImuZeroGyroMaxRadS;
    if (!valid) { ResetWindow(); return; }
    if (count_ && now_us <= last_us_) { ResetWindow(); return; }
    if (count_ && now_us - last_us_ > uint64_t(kImuZeroMaxGapMs) * 1000u) ResetWindow();
    if (!count_)
    {
      window_start_us_ = now_us; accel_min_ = accel_max_ = accel_norm_g;
      for (unsigned i = 0; i < 3; ++i) minimum_[i] = maximum_[i] = gyro[i];
    }
    accel_min_ = std::min(accel_min_, accel_norm_g); accel_max_ = std::max(accel_max_, accel_norm_g);
    for (unsigned i = 0; i < 3; ++i)
    {
      minimum_[i] = std::min(minimum_[i], gyro[i]); maximum_[i] = std::max(maximum_[i], gyro[i]);
      sum_[i] += gyro[i];
      if (maximum_[i] - minimum_[i] > kImuZeroGyroSpreadRadS) { ResetWindow(); return; }
    }
    if (accel_max_ - accel_min_ > kImuZeroAccelSpreadG) { ResetWindow(); return; }
    last_us_ = now_us;
    ++count_;
    if (count_ < kImuZeroSamples || now_us - window_start_us_ < uint64_t(kImuZeroMinMs) * 1000u) return;
    for (unsigned i = 0; i < 3; ++i)
    {
      bias_[i] = sum_[i] / static_cast<float>(count_);
      if (std::abs(bias_[i]) > kImuZeroMeanMaxRadS) { ResetWindow(); return; }
    }
    state_ = State::Ready;
  }
  State GetState() const { return state_; }
  uint32_t Count() const { return count_; }
  float Bias(unsigned i) const { return i < 3 && state_ == State::Ready ? bias_[i] : 0.0f; }

 private:
  void ResetWindow()
  {
    count_ = 0; last_us_ = 0;
    for (unsigned i = 0; i < 3; ++i) sum_[i] = 0;
  }
  State state_ = State::Collecting;
  bool started_ = false;
  uint64_t start_us_ = 0, window_start_us_ = 0, last_us_ = 0;
  uint32_t count_ = 0;
  float sum_[3] = {}, minimum_[3] = {}, maximum_[3] = {}, bias_[3] = {};
  float accel_min_ = 0, accel_max_ = 0;
};
}

// 通用一阶低通与带低通的微秒级微分器，供电机与 IMU 共用；跨周角度处理见 imu_observation.hpp。
#pragma once
#include <cstdint>

namespace drv
{

template <typename T>
class FirstOrderLowPass
{
 public:
  explicit FirstOrderLowPass(float cutoff_hz) : cutoff_hz_(cutoff_hz) {}

  void SetCutoff(float cutoff_hz) { cutoff_hz_ = cutoff_hz; Reset(); }

  const T& Update(const T& input, float dt)
  {
    if (!initialized_ || cutoff_hz_ <= 0.0f || dt <= 0.0f)
    {
      state_ = input;
      initialized_ = true;
      return state_;
    }

    constexpr float kTwoPi = 6.283185307f;
    const float tau = 1.0f / (kTwoPi * cutoff_hz_);
    const float alpha = dt / (tau + dt);
    state_ += (input - state_) * alpha;
    return state_;
  }

  void Reset() { initialized_ = false; }
  const T& Value() const { return state_; }
  bool Initialized() const { return initialized_; }

 private:
  float cutoff_hz_;
  T state_{};
  bool initialized_ = false;
};

// 微秒级时间戳差分并过一阶低通；同时间戳重复调用保持当前微分值，超窗或间隔过短自动复位。
class FilteredDerivative
{
 public:
  explicit FilteredDerivative(float cutoff_hz) : filter_(cutoff_hz) {}

  float Update(float value, uint64_t sample_us, uint64_t timeout_us, uint64_t min_dt_us = 100u)
  {
    if (!have_sample_ || sample_us != last_sample_us_)
    {
      const uint64_t elapsed_us = sample_us - last_sample_us_;
      if (have_sample_ && elapsed_us >= min_dt_us && elapsed_us < timeout_us)
      {
        const float elapsed_s = static_cast<float>(elapsed_us) * 1e-6f;
        derivative_ = filter_.Update((value - last_value_) / elapsed_s, elapsed_s);
      }
      else
      {
        derivative_ = 0.0f;
        filter_.Reset();
      }
      last_value_ = value;
      last_sample_us_ = sample_us;
      have_sample_ = true;
    }
    return derivative_;
  }

  void Reset()
  {
    have_sample_ = false;
    derivative_ = 0.0f;
    filter_.Reset();
  }

  float Value() const { return derivative_; }

 private:
  FirstOrderLowPass<float> filter_;
  uint64_t last_sample_us_ = 0u;
  float last_value_ = 0.0f;
  float derivative_ = 0.0f;
  bool have_sample_ = false;
};

}  // drv 命名空间结束。

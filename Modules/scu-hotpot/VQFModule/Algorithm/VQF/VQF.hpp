#pragma once

#include <cmath>
#include <concepts>
#include <expected>

#include "VQFParams.hpp"
#include "VQFTypes.hpp"
#include "detail/VQFCore.hpp"

namespace VQF
{

/**
 * @brief 固定内存的在线 full VQF 姿态滤波器。
 *
 * Update 热路径不执行输入有效性检查。调用者必须只提交有限值，并保证 gyro、
 * accel、mag 已映射到同一个右手传感器坐标系。违反该前置条件可能污染内部状态，
 * 此后应丢弃实例或调用 Reset()，不能依赖输出自动恢复。
 */
template <std::floating_point Scalar>
class Filter final
{
 public:
  static std::expected<Filter, ConfigError> Create(
      const Params<Scalar>& params,
      const SamplingPeriods<Scalar>& sampling_periods) noexcept
  {
    const ConfigError error = Validate(params, sampling_periods);
    if (error != ConfigError::None)
    {
      return std::unexpected(error);
    }
    return Filter(params, sampling_periods);
  }

  Filter(const Filter&) = default;
  Filter(Filter&&) = default;
  Filter& operator=(const Filter&) = default;
  Filter& operator=(Filter&&) = default;
  ~Filter() = default;

  void Update(const GyroscopeSample<Scalar>& sample) noexcept
  {
    const Scalar value[3] = {sample.rad_per_second.x, sample.rad_per_second.y,
                             sample.rad_per_second.z};
    core_.updateGyr(value);
  }

  void Update(const AccelerometerSample<Scalar>& sample) noexcept
  {
    const Scalar value[3] = {sample.meters_per_second_squared.x,
                             sample.meters_per_second_squared.y,
                             sample.meters_per_second_squared.z};
    core_.updateAcc(value);
  }

  void Update(const MagnetometerSample<Scalar>& sample) noexcept
  {
    const Scalar value[3] = {sample.field.x, sample.field.y, sample.field.z};
    core_.updateMag(value);
  }

  void Update(const Imu6Sample<Scalar>& sample) noexcept
  {
    Update(sample.gyroscope);
    Update(sample.accelerometer);
  }

  void Update(const Imu9Sample<Scalar>& sample) noexcept
  {
    Update(sample.gyroscope);
    Update(sample.accelerometer);
    Update(sample.magnetometer);
  }

  [[nodiscard]] Estimate<Scalar> GetEstimate() const noexcept
  {
    Scalar orientation_3d[4];
    Scalar orientation_6d[4];
    Scalar orientation_9d[4];
    Scalar bias[3];
    core_.getQuat3D(orientation_3d);
    core_.getQuat6D(orientation_6d);
    core_.getQuat9D(orientation_9d);
    const Scalar uncertainty = core_.getBiasEstimate(bias);

    return {
        ToQuaternion(orientation_3d), ToQuaternion(orientation_6d),
        ToQuaternion(orientation_9d), core_.getDelta(),
        {bias[0], bias[1], bias[2]},  uncertainty,
        core_.getRestDetected(),      core_.getMagDistDetected(),
    };
  }

  /**
   * @brief 获取无磁力计的 6D 姿态四元数，顺序为 [w, x, y, z]。
   */
  [[nodiscard]] Quaternion<Scalar> GetOrientation6D() const noexcept
  {
    Scalar value[4];
    core_.getQuat6D(value);
    return ToQuaternion(value);
  }

  /**
   * @brief 使用当前 VQF bias 估计修正传感器坐标系角速度。
   * @param sample 最新 gyro 样本，单位 rad/s
   * @return 传感器坐标系中的 bias-corrected 角速度，单位 rad/s
   */
  [[nodiscard]] Vector3<Scalar> GetBiasCorrectedGyroscope(
      const GyroscopeSample<Scalar>& sample) const noexcept
  {
    const auto& bias = core_.getState().bias;
    return {
        sample.rad_per_second.x - bias[0],
        sample.rad_per_second.y - bias[1],
        sample.rad_per_second.z - bias[2],
    };
  }

  /**
   * @brief 获取 VQF 倾角通道低通后的 6D 地球系加速度。
   *
   * 使用 Params::tauAcc 对加速度进行二阶 Butterworth 低通，并旋转到无磁航向
   * 约束的 6D 地球坐标系。保留输入单位和重力分量。
   */
  [[nodiscard]] Vector3<Scalar> GetFilteredAcceleration6D() const noexcept
  {
    Scalar value[3];
    core_.getFilteredAcc6D(value);
    return {value[0], value[1], value[2]};
  }

  void Reset() noexcept { core_.resetState(); }

 private:
  Filter(const Params<Scalar>& params,
         const SamplingPeriods<Scalar>& sampling_periods) noexcept
      : core_(params, sampling_periods.gyroscope_seconds,
              sampling_periods.accelerometer_seconds,
              sampling_periods.magnetometer_seconds)
  {
  }

  static bool IsFinite(Scalar value) noexcept { return std::isfinite(value); }

  static bool IsFinitePositive(Scalar value) noexcept
  {
    return IsFinite(value) && value > Scalar(0);
  }

  static bool IsFiniteNonnegative(Scalar value) noexcept
  {
    return IsFinite(value) && value >= Scalar(0);
  }

  static ConfigError ValidateDerivedBiasCoefficients(
      const Params<Scalar>& params, const SamplingPeriods<Scalar>& periods) noexcept
  {
    const Scalar scaled_initial_sigma = params.biasSigmaInit * Scalar(100.0);
    const Scalar bias_p0 = scaled_initial_sigma * scaled_initial_sigma;
    if (!IsFinite(bias_p0)) return ConfigError::InvalidBiasSigmaInit;

    const Scalar bias_noise_numerator = Scalar(100.0) * periods.accelerometer_seconds;
    if (!IsFinite(bias_noise_numerator)) return ConfigError::InvalidAccelerometerPeriod;
    const Scalar bias_v = bias_noise_numerator / params.biasForgettingTime;
    if (!IsFinitePositive(bias_v)) return ConfigError::InvalidBiasForgettingTime;

    const Scalar scaled_motion_sigma = params.biasSigmaMotion * Scalar(100.0);
    const Scalar p_motion = scaled_motion_sigma * scaled_motion_sigma;
    if (!IsFinitePositive(p_motion)) return ConfigError::InvalidBiasSigmaMotion;
    const Scalar bias_motion_w = p_motion * p_motion / bias_v + p_motion;
    if (!IsFinitePositive(bias_motion_w))
      return ConfigError::InvalidDerivedBiasCoefficients;
    const Scalar vertical_factor = params.biasVerticalForgettingFactor > Scalar(1e-10)
                                       ? params.biasVerticalForgettingFactor
                                       : Scalar(1e-10);
    const Scalar bias_vertical_w = bias_motion_w / vertical_factor;
    if (!IsFinitePositive(bias_vertical_w))
      return ConfigError::InvalidDerivedBiasCoefficients;

    const Scalar scaled_rest_sigma = params.biasSigmaRest * Scalar(100.0);
    const Scalar p_rest = scaled_rest_sigma * scaled_rest_sigma;
    if (!IsFinitePositive(p_rest)) return ConfigError::InvalidBiasSigmaRest;
    const Scalar bias_rest_w = p_rest * p_rest / bias_v + p_rest;
    if (!IsFinitePositive(bias_rest_w))
      return ConfigError::InvalidDerivedBiasCoefficients;

    return ConfigError::None;
  }

  static ConfigError Validate(const Params<Scalar>& params,
                              const SamplingPeriods<Scalar>& periods) noexcept
  {
    if (!IsFinitePositive(periods.gyroscope_seconds))
      return ConfigError::InvalidGyroscopePeriod;
    if (!IsFinitePositive(periods.accelerometer_seconds))
      return ConfigError::InvalidAccelerometerPeriod;
    if (!IsFinitePositive(periods.magnetometer_seconds))
      return ConfigError::InvalidMagnetometerPeriod;
    if (!IsFinitePositive(params.tauAcc)) return ConfigError::InvalidTauAcc;
    if (!IsFiniteNonnegative(params.tauMag)) return ConfigError::InvalidTauMag;
    if (!IsFiniteNonnegative(params.biasSigmaInit))
      return ConfigError::InvalidBiasSigmaInit;
    if (!IsFinitePositive(params.biasForgettingTime))
      return ConfigError::InvalidBiasForgettingTime;
    if (!IsFinitePositive(params.biasClip)) return ConfigError::InvalidBiasClip;
    if (!IsFinitePositive(params.biasSigmaMotion))
      return ConfigError::InvalidBiasSigmaMotion;
    if (!IsFinitePositive(params.biasVerticalForgettingFactor))
      return ConfigError::InvalidBiasVerticalForgettingFactor;
    if (!IsFinitePositive(params.biasSigmaRest)) return ConfigError::InvalidBiasSigmaRest;
    if (!IsFiniteNonnegative(params.restMinT)) return ConfigError::InvalidRestMinTime;
    if (!IsFinitePositive(params.restFilterTau)) return ConfigError::InvalidRestFilterTau;
    if (!IsFinitePositive(params.restThGyr))
      return ConfigError::InvalidRestGyroscopeThreshold;
    if (!IsFinitePositive(params.restThAcc))
      return ConfigError::InvalidRestAccelerometerThreshold;
    if (!IsFinite(params.magCurrentTau) ||
        !(params.magCurrentTau == Scalar(-1) || params.magCurrentTau > Scalar(0)))
      return ConfigError::InvalidMagCurrentTau;
    if (!IsFiniteNonnegative(params.magRefTau))
      return ConfigError::InvalidMagReferenceTau;
    if (!IsFiniteNonnegative(params.magNormTh))
      return ConfigError::InvalidMagNormThreshold;
    if (!IsFinite(params.magDipTh) || params.magDipTh < Scalar(0) ||
        params.magDipTh > Scalar(180))
      return ConfigError::InvalidMagDipThreshold;
    if (!IsFiniteNonnegative(params.magNewTime)) return ConfigError::InvalidMagNewTime;
    if (!IsFiniteNonnegative(params.magNewFirstTime))
      return ConfigError::InvalidMagNewFirstTime;
    if (!IsFiniteNonnegative(params.magNewMinGyr))
      return ConfigError::InvalidMagNewMinimumGyroscope;
    if (!IsFiniteNonnegative(params.magMinUndisturbedTime))
      return ConfigError::InvalidMagMinimumUndisturbedTime;
    if (!IsFiniteNonnegative(params.magMaxRejectionTime))
      return ConfigError::InvalidMagMaximumRejectionTime;
    if (!IsFinitePositive(params.magRejectionFactor))
      return ConfigError::InvalidMagRejectionFactor;
    return ValidateDerivedBiasCoefficients(params, periods);
  }

  static Quaternion<Scalar> ToQuaternion(const Scalar value[4]) noexcept
  {
    return {value[0], value[1], value[2], value[3]};
  }

  detail::Core<Scalar> core_;
};

}  // namespace VQF

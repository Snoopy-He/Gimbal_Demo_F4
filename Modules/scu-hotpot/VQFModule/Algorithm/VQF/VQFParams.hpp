#pragma once

#include <concepts>

namespace VQF
{

template <std::floating_point Scalar>
struct Params
{
  Scalar tauAcc = Scalar(3.0);
  Scalar tauMag = Scalar(9.0);
  bool motionBiasEstEnabled = true;
  bool restBiasEstEnabled = true;
  bool magDistRejectionEnabled = true;
  Scalar biasSigmaInit = Scalar(0.5);
  Scalar biasForgettingTime = Scalar(100.0);
  Scalar biasClip = Scalar(2.0);
  Scalar biasSigmaMotion = Scalar(0.1);
  Scalar biasVerticalForgettingFactor = Scalar(0.0001);
  Scalar biasSigmaRest = Scalar(0.03);
  Scalar restMinT = Scalar(1.5);
  Scalar restFilterTau = Scalar(0.5);
  Scalar restThGyr = Scalar(2.0);
  Scalar restThAcc = Scalar(0.5);
  Scalar magCurrentTau = Scalar(0.05);
  Scalar magRefTau = Scalar(20.0);
  Scalar magNormTh = Scalar(0.1);
  Scalar magDipTh = Scalar(10.0);
  Scalar magNewTime = Scalar(20.0);
  Scalar magNewFirstTime = Scalar(5.0);
  Scalar magNewMinGyr = Scalar(20.0);
  Scalar magMinUndisturbedTime = Scalar(0.5);
  Scalar magMaxRejectionTime = Scalar(60.0);
  Scalar magRejectionFactor = Scalar(2.0);
};

template <std::floating_point Scalar>
struct SamplingPeriods
{
  Scalar gyroscope_seconds;
  Scalar accelerometer_seconds;
  Scalar magnetometer_seconds;
};

enum class ConfigError
{
  None,
  InvalidGyroscopePeriod,
  InvalidAccelerometerPeriod,
  InvalidMagnetometerPeriod,
  InvalidTauAcc,
  InvalidTauMag,
  InvalidBiasSigmaInit,
  InvalidBiasForgettingTime,
  InvalidBiasClip,
  InvalidBiasSigmaMotion,
  InvalidBiasVerticalForgettingFactor,
  InvalidBiasSigmaRest,
  InvalidDerivedBiasCoefficients,
  InvalidRestMinTime,
  InvalidRestFilterTau,
  InvalidRestGyroscopeThreshold,
  InvalidRestAccelerometerThreshold,
  InvalidMagCurrentTau,
  InvalidMagReferenceTau,
  InvalidMagNormThreshold,
  InvalidMagDipThreshold,
  InvalidMagNewTime,
  InvalidMagNewFirstTime,
  InvalidMagNewMinimumGyroscope,
  InvalidMagMinimumUndisturbedTime,
  InvalidMagMaximumRejectionTime,
  InvalidMagRejectionFactor,
};

}  // namespace VQF

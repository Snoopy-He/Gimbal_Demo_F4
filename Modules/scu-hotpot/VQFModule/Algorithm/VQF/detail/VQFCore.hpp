#pragma once

#include <stddef.h>

#include <algorithm>
#include <cmath>
#include <concepts>
#include <limits>

#include "../VQFParams.hpp"

namespace VQF::detail
{

inline constexpr double kPi = 3.14159265358979323846264338327950288;
inline constexpr double kSqrt2 = 1.41421356237309504880168872420969808;

template <std::floating_point Scalar>
constexpr Scalar square(Scalar value) noexcept
{
  return value * value;
}

/**
 * @brief Struct containing the filter state of the VQF class.
 *
 * The relevant parts of the state can be accessed via functions of the VQF class, e.g.
 * VQF::getQuat6D(), VQF::getQuat9D(), VQF::getGyrBiasEstimate(),
 * VQF::setGyrBiasEstimate(), VQF::getRestDetected() and VQF::getMagDistDetected(). To
 * reset the state to the initial values, use VQF::resetState().
 *
 * Direct access to the full state is typically not needed but can be useful in some
 * cases, e.g. for debugging. For this purpose, the state can be accessed by
 * VQF::getState() and set by VQF::setState().
 */
template <std::floating_point Scalar>
struct State
{
  /**
   * @brief Angular velocity strapdown integration quaternion
   * \f$^{\mathcal{S}_i}_{\mathcal{I}_i}\mathbf{q}\f$.
   */
  Scalar gyrQuat[4];
  /**
   * @brief Inclination correction quaternion
   * \f$^{\mathcal{I}_i}_{\mathcal{E}_i}\mathbf{q}\f$.
   */
  Scalar accQuat[4];
  /**
   * @brief Heading difference \f$\delta\f$ between \f$\mathcal{E}_i\f$ and
   * \f$\mathcal{E}\f$.
   *
   * \f$^{\mathcal{E}_i}_{\mathcal{E}}\mathbf{q} = \begin{bmatrix}\cos\frac{\delta}{2} & 0
   * & 0 &
   * \sin\frac{\delta}{2}\end{bmatrix}^T\f$.
   */
  Scalar delta;
  /**
   * @brief True if it has been detected that the IMU is currently at rest.
   *
   * Used to switch between rest and motion gyroscope bias estimation.
   */
  bool restDetected;
  /**
   * @brief True if magnetic disturbances have been detected.
   */
  bool magDistDetected;

  /**
   * @brief Last low-pass filtered acceleration in the \f$\mathcal{I}_i\f$ frame.
   */
  Scalar lastAccLp[3];
  /**
   * @brief Internal low-pass filter state for #lastAccLp.
   */
  double accLpState[3 * 2];
  /**
   * @brief Last inclination correction angular rate.
   *
   * Change to inclination correction quaternion
   * \f$^{\mathcal{I}_i}_{\mathcal{E}_i}\mathbf{q}\f$ performed in the last accelerometer
   * update, expressed as an angular rate (in rad/s).
   */
  Scalar lastAccCorrAngularRate;

  /**
   * @brief Gain used for heading correction to ensure fast initial convergence.
   *
   * This value is used as the gain for heading correction in the beginning if it is
   * larger than the normal filter gain. It is initialized to 1 and then updated to 0.5,
   * 0.33, 0.25, ... After Params<Scalar>::tauMag seconds, it is set to zero.
   */
  Scalar kMagInit;
  /**
   * @brief Last heading disagreement angle.
   *
   * Disagreement between the heading \f$\hat\delta\f$ estimated from the last
   * magnetometer sample and the state
   * \f$\delta\f$ (in rad).
   */
  Scalar lastMagDisAngle;
  /**
   * @brief Last heading correction angular rate.
   *
   * Change to heading \f$\delta\f$ performed in the last magnetometer update,
   * expressed as an angular rate (in rad/s).
   */
  Scalar lastMagCorrAngularRate;

  /**
   * @brief Current gyroscope bias estimate (in rad/s).
   */
  Scalar bias[3];
  /**
   * @brief Covariance matrix of the gyroscope bias estimate.
   *
   * The 3x3 matrix is stored in row-major order. Note that for numeric reasons the
   * internal unit used is 0.01 °/s, i.e. to get the standard deviation in degrees per
   * second use \f$\sigma = \frac{\sqrt{p_{ii}}}{100}\f$.
   */
  Scalar biasP[9];

  /**
   * @brief Internal state of the Butterworth low-pass filter for the rotation matrix
   * coefficients used in motion bias estimation.
   */
  double motionBiasEstRLpState[9 * 2];
  /**
   * @brief Internal low-pass filter state for the rotated bias estimate used in motion
   * bias estimation.
   */
  double motionBiasEstBiasLpState[2 * 2];
  /**
   * @brief Last (squared) deviations from the reference of the last sample used in rest
   * detection.
   *
   * Looking at those values can be useful to understand how rest detection is working and
   * which thresholds are suitable. The array contains the last values for gyroscope and
   * accelerometer in the respective units. Note that the values are squared.
   *
   * The method VQF::getRelativeRestDeviations() provides an easier way to obtain and
   * interpret those values.
   */
  Scalar restLastSquaredDeviations[2];
  /**
   * @brief The current duration for which all sensor readings are within the rest
   * detection thresholds.
   *
   * Rest is detected if this value is larger or equal to Params<Scalar>::restMinT.
   */
  Scalar restT;
  /**
   * @brief Last low-pass filtered gyroscope measurement used as the reference for rest
   * detection.
   *
   * Note that this value is also used for gyroscope bias estimation when rest is
   * detected.
   */
  Scalar restLastGyrLp[3];
  /**
   * @brief Internal low-pass filter state for #restLastGyrLp.
   */
  double restGyrLpState[3 * 2];
  /**
   * @brief Last low-pass filtered accelerometer measurement used as the reference for
   * rest detection.
   */
  Scalar restLastAccLp[3];
  /**
   * @brief Internal low-pass filter state for #restLastAccLp.
   */
  double restAccLpState[3 * 2];

  /**
   * @brief Norm of the currently accepted magnetic field reference.
   *
   * A value of -1 indicates that no homogeneous field is found yet.
   */
  Scalar magRefNorm;
  /**
   * @brief Dip angle of the currently accepted magnetic field reference.
   */
  Scalar magRefDip;
  /**
   * @brief The current duration for which the current norm and dip are close to the
   * reference.
   *
   * The magnetic field is regarded as undisturbed when this value reaches
   * Params<Scalar>::magMinUndisturbedTime.
   */
  Scalar magUndisturbedT;
  /**
   * @brief The current duration for which the magnetic field was rejected.
   *
   * If the magnetic field is disturbed and this value is smaller than
   * Params<Scalar>::magMaxRejectionTime, heading correction updates are fully disabled.
   */
  Scalar magRejectT;
  /**
   * @brief Norm of the alternative magnetic field reference currently being evaluated.
   */
  Scalar magCandidateNorm;
  /**
   * @brief Dip angle of the alternative magnetic field reference currently being
   * evaluated.
   */
  Scalar magCandidateDip;
  /**
   * @brief The current duration for which the norm and dip are close to the candidate.
   *
   * If this value exceeds Params<Scalar>::magNewTime (or Params<Scalar>::magNewFirstTime
   * if #magRefNorm < 0), the current candidate is accepted as the new reference.
   */
  Scalar magCandidateT;
  /**
   * @brief Norm and dip angle of the current magnetometer measurements.
   *
   * Slightly low-pass filtered, see Params<Scalar>::magCurrentTau.
   */
  Scalar magNormDip[2];
  /**
   * @brief Internal low-pass filter state for the current norm and dip angle.
   */
  double magNormDipLpState[2 * 2];
};

/**
 * @brief Struct containing coefficients used by the VQF class.
 *
 * Coefficients are values that depend on the parameters and the sampling times, but do
 * not change during update steps. They are calculated in VQF::setup().
 */
template <std::floating_point Scalar>
struct Coefficients
{
  /**
   * @brief Sampling time of the gyroscope measurements (in seconds).
   */
  Scalar gyrTs;
  /**
   * @brief Sampling time of the accelerometer measurements (in seconds).
   */
  Scalar accTs;
  /**
   * @brief Sampling time of the magnetometer measurements (in seconds).
   */
  Scalar magTs;

  /**
   * @brief Numerator coefficients of the acceleration low-pass filter.
   *
   * The array contains \f$\begin{bmatrix}b_0 & b_1 & b_2\end{bmatrix}\f$.
   */
  double accLpB[3];
  /**
   * @brief Denominator coefficients of the acceleration low-pass filter.
   *
   * The array contains \f$\begin{bmatrix}a_1 & a_2\end{bmatrix}\f$ and \f$a_0=1\f$.
   */
  double accLpA[2];

  /**
   * @brief Gain of the first-order filter used for heading correction.
   */
  Scalar kMag;

  /**
   * @brief Variance of the initial gyroscope bias estimate.
   */
  Scalar biasP0;
  /**
   * @brief System noise variance used in gyroscope bias estimation.
   */
  Scalar biasV;
  /**
   * @brief Measurement noise variance for the motion gyroscope bias estimation update.
   */
  Scalar biasMotionW;
  /**
   * @brief Measurement noise variance for the motion gyroscope bias estimation update in
   * vertical direction.
   */
  Scalar biasVerticalW;
  /**
   * @brief Measurement noise variance for the rest gyroscope bias estimation update.
   */
  Scalar biasRestW;

  /**
   * @brief Numerator coefficients of the gyroscope measurement low-pass filter for rest
   * detection.
   */
  double restGyrLpB[3];
  /**
   * @brief Denominator coefficients of the gyroscope measurement low-pass filter for rest
   * detection.
   */
  double restGyrLpA[2];
  /**
   * @brief Numerator coefficients of the accelerometer measurement low-pass filter for
   * rest detection.
   */
  double restAccLpB[3];
  /**
   * @brief Denominator coefficients of the accelerometer measurement low-pass filter for
   * rest detection.
   */
  double restAccLpA[2];

  /**
   * @brief Gain of the first-order filter used for to update the magnetic field reference
   * and candidate.
   */
  Scalar kMagRef;
  /**
   * @brief Numerator coefficients of the low-pass filter for the current magnetic norm
   * and dip.
   */
  double magNormDipLpB[3];
  /**
   * @brief Denominator coefficients of the low-pass filter for the current magnetic norm
   * and dip.
   */
  double magNormDipLpA[2];
};

/**
 * @brief A Versatile Quaternion-based Filter for IMU Orientation Estimation.
 *
 * \rst
 * This class implements the orientation estimation filter described in the following
 * publication:
 *
 *
 *     D. Laidig and T. Seel. "VQF: Highly Accurate IMU Orientation Estimation with Bias
 * Estimation and Magnetic Disturbance Rejection." Information Fusion 2023, 91, 187--204.
 *     `doi:10.1016/j.inffus.2022.10.014 <https://doi.org/10.1016/j.inffus.2022.10.014>`_.
 *     [Accepted manuscript available at `arXiv:2203.17024
 * <https://arxiv.org/abs/2203.17024>`_.]
 *
 * The filter can perform simultaneous 6D (magnetometer-free) and 9D (gyr+acc+mag) sensor
 * fusion and can also be used without magnetometer data. It performs rest detection,
 * gyroscope bias estimation during rest and motion, and magnetic disturbance detection
 * and rejection. Different sampling rates for gyroscopes, accelerometers, and
 * magnetometers are supported as well. While in most cases, the defaults will be
 * reasonable, the algorithm can be influenced via a number of tuning parameters.
 *
 * To use this C++ implementation,
 *
 * 1. create a instance of the class and provide the sampling time and, optionally,
 * parameters
 * 2. for every sample, call one of the update functions to feed the algorithm with IMU
 * data
 * 3. access the estimation results with :meth:`getQuat6D() <VQF.getQuat6D>`,
 * :meth:`getQuat9D() <VQF.getQuat9D>` and the other getter methods.
 *
 * If the full data is available in (row-major) data buffers, you can use
 * :meth:`updateBatch() <VQF.updateBatch>`.
 *
 * This class is the main C++ implementation of the algorithm. Depending on use case and
 * programming language of choice, the following alternatives might be useful:
 *
 * +------------------------+--------------------------+--------------------------+---------------------------+
 * |                        | Full Version             | Basic Version            |
 * Offline Version           | |                        |                          | | |
 * +========================+==========================+==========================+===========================+
 * | **C++**                | **VQF (this class)**     | :cpp:class:`BasicVQF`    |
 * :cpp:func:`offlineVQF`    |
 * +------------------------+--------------------------+--------------------------+---------------------------+
 * | **Python/C++ (fast)**  | :py:class:`vqf.VQF`      | :py:class:`vqf.BasicVQF` |
 * :py:meth:`vqf.offlineVQF` |
 * +------------------------+--------------------------+--------------------------+---------------------------+
 * | **Pure Python (slow)** | :py:class:`vqf.PyVQF`    | --                       | -- |
 * +------------------------+--------------------------+--------------------------+---------------------------+
 * | **Pure Matlab (slow)** | :mat:class:`VQF.m <VQF>` | --                       | -- |
 * +------------------------+--------------------------+--------------------------+---------------------------+
 * \endrst
 */

template <std::floating_point Scalar>
class Core
{
 public:
  /**
   * Initializes the object with default parameters.
   *
   * In the most common case (using the default parameters and all data being sampled with
   * the same frequency, create the class like this:
   * \rst
   * .. code-block:: c++
   *
   *     VQF vqf(0.01); // 0.01 s sampling time, i.e. 100 Hz
   * \endrst
   *
   * @param gyrTs sampling time of the gyroscope measurements in seconds
   * @param accTs sampling time of the accelerometer measurements in seconds (the value of
   * `gyrTs` is used if set to -1)
   * @param magTs sampling time of the magnetometer measurements in seconds (the value of
   * `gyrTs` is used if set to -1)
   *
   */
  Core(Scalar gyrTs, Scalar accTs = -1.0, Scalar magTs = -1.0);
  /**
   * @brief Initializes the object with custom parameters.
   *
   * Example code to create an object with magnetic disturbance rejection disabled:
   * \rst
   * .. code-block:: c++
   *
   *     Params<Scalar> params;
   *     params.magDistRejectionEnabled = false;
   *     VQF vqf(0.01); // 0.01 s sampling time, i.e. 100 Hz
   * \endrst
   *
   * @param initialParams Params<Scalar> struct containing the desired parameters
   * @param gyrTs sampling time of the gyroscope measurements in seconds
   * @param accTs sampling time of the accelerometer measurements in seconds (the value of
   * `gyrTs` is used if set to -1)
   * @param magTs sampling time of the magnetometer measurements in seconds (the value of
   * `gyrTs` is used if set to -1)
   */
  Core(const Params<Scalar>& initialParams, Scalar gyrTs, Scalar accTs = -1.0,
       Scalar magTs = -1.0);

  /**
   * @brief Performs gyroscope update step.
   *
   * It is only necessary to call this function directly if gyroscope, accelerometers and
   * magnetometers have different sampling rates. Otherwise, simply use #update().
   *
   * @param gyr gyroscope measurement in rad/s
   */
  void updateGyr(const Scalar gyr[3]);
  /**
   * @brief Performs accelerometer update step.
   *
   * It is only necessary to call this function directly if gyroscope, accelerometers and
   * magnetometers have different sampling rates. Otherwise, simply use #update().
   *
   * Should be called after #updateGyr and before #updateMag.
   *
   * @param acc accelerometer measurement in m/s²
   */
  void updateAcc(const Scalar acc[3]);
  /**
   * @brief Performs magnetometer update step.
   *
   * It is only necessary to call this function directly if gyroscope, accelerometers and
   * magnetometers have different sampling rates. Otherwise, simply use #update().
   *
   * Should be called after #updateAcc.
   *
   * @param mag magnetometer measurement in arbitrary units
   */
  void updateMag(const Scalar mag[3]);
  /**
   * @brief Performs filter update step for one sample (magnetometer-free).
   * @param gyr gyroscope measurement in rad/s
   * @param acc accelerometer measurement in m/s²
   */
  void update(const Scalar gyr[3], const Scalar acc[3]);
  /**
   * @brief Performs filter update step for one sample (with magnetometer measurement).
   * @param gyr gyroscope measurement in rad/s
   * @param acc accelerometer measurement in m/s²
   * @param mag magnetometer measurement in arbitrary units
   */
  void update(const Scalar gyr[3], const Scalar acc[3], const Scalar mag[3]);

  /**
   * @brief Performs batch update for multiple samples at once.
   *
   * In order to use this function, the input data must be available in an array in
   * row-major order. A null pointer can be passed for mag in order to skip the
   * magnetometer update. All data must have the same sampling rate.
   *
   * The output pointer arguments must be null pointers or point to sufficiently large
   * data buffers.
   *
   * Example usage:
   * \rst
   * .. code-block:: c++
   *
   *     int N = 1000;
   *     double gyr[N*3]; // fill with gyroscope measurements in rad/s
   *     double acc[N*3]; // fill will accelerometer measurements in m/s²
   *     double mag[N*3]; // fill with magnetometer measurements (arbitrary units)
   *     double quat9D[N*4]; // output buffer
   *
   *     VQF vqf(0.01); // 0.01 s sampling time, i.e. 100 Hz
   *     vqf.updateBatch(gyr, acc, mag, N, nullptr, quat9D, nullptr, nullptr, nullptr,
   * nullptr, nullptr);
   * \endrst
   *
   * @param gyr gyroscope measurement in rad/s (N*3 elements, must not be null)
   * @param acc accelerometer measurement in m/s² (N*3 elements, must not be null)
   * @param mag magnetometer measurement in arbitrary units (N*3 elements, can be a null
   * pointer)
   * @param N number of samples
   * @param out6D output buffer for the 6D quaternion (N*4 elements, can be a null
   * pointer)
   * @param out9D output buffer for the 9D quaternion (N*4 elements, can be a null
   * pointer)
   * @param outDelta output buffer for heading difference angle (N elements, can be a null
   * pointer)
   * @param outBias output buffer for the gyroscope bias estimate (N*3 elements, can be a
   * null pointer)
   * @param outBiasSigma output buffer for the bias estimation uncertainty (N elements,
   * can be a null pointer)
   * @param outRest output buffer for the rest detection state (N elements, can be a null
   * pointer)
   * @param outMagDist output buffer for the magnetic disturbance state (N elements, can
   * be a null pointer)
   */
  void updateBatch(const Scalar gyr[], const Scalar acc[], const Scalar mag[], size_t N,
                   Scalar out6D[], Scalar out9D[], Scalar outDelta[], Scalar outBias[],
                   Scalar outBiasSigma[], bool outRest[], bool outMagDist[]);

  /**
   * @brief Returns the angular velocity strapdown integration quaternion
   * \f$^{\mathcal{S}_i}_{\mathcal{I}_i}\mathbf{q}\f$.
   * @param out output array for the quaternion
   */
  void getQuat3D(Scalar out[4]) const;
  /**
   * @brief Returns the 6D (magnetometer-free) orientation quaternion
   * \f$^{\mathcal{S}_i}_{\mathcal{E}_i}\mathbf{q}\f$.
   * @param out output array for the quaternion
   */
  void getQuat6D(Scalar out[4]) const;
  /**
   * @brief Returns the 9D (with magnetometers) orientation quaternion
   * \f$^{\mathcal{S}_i}_{\mathcal{E}}\mathbf{q}\f$.
   * @param out output array for the quaternion
   */
  void getQuat9D(Scalar out[4]) const;
  /**
   * @brief Returns the low-pass filtered acceleration in the 6D earth frame.
   *
   * The value is filtered by Params<Scalar>::tauAcc. Its input unit is
   * preserved (normally m/s^2), and gravity is not removed.
   *
   * @param out output array for the filtered acceleration
   */
  void getFilteredAcc6D(Scalar out[3]) const;
  /**
   * @brief Returns the heading difference \f$\delta\f$ between \f$\mathcal{E}_i\f$ and
   * \f$\mathcal{E}\f$.
   *
   * \f$^{\mathcal{E}_i}_{\mathcal{E}}\mathbf{q} = \begin{bmatrix}\cos\frac{\delta}{2} & 0
   * & 0 &
   * \sin\frac{\delta}{2}\end{bmatrix}^T\f$.
   *
   * @return delta angle in rad (State<Scalar>::delta)
   */
  Scalar getDelta() const;

  /**
   * @brief Returns the current gyroscope bias estimate and the uncertainty.
   *
   * The returned standard deviation sigma represents the estimation uncertainty in the
   * worst direction and is based on an upper bound of the largest eigenvalue of the
   * covariance matrix.
   *
   * @param out output array for the gyroscope bias estimate (rad/s)
   * @return standard deviation sigma of the estimation uncertainty (rad/s)
   */
  Scalar getBiasEstimate(Scalar out[3]) const;
  /**
   * @brief Sets the current gyroscope bias estimate and the uncertainty.
   *
   * If a value for the uncertainty sigma is given, the covariance matrix is set to a
   * corresponding scaled identity matrix.
   *
   * @param bias gyroscope bias estimate (rad/s)
   * @param sigma standard deviation of the estimation uncertainty (rad/s) - set to -1
   * (default) in order to not change the estimation covariance matrix
   */
  void setBiasEstimate(Scalar bias[3], Scalar sigma = -1.0);
  /**
   * @brief Returns true if rest was detected.
   */
  bool getRestDetected() const;
  /**
   * @brief Returns true if a disturbed magnetic field was detected.
   */
  bool getMagDistDetected() const;
  /**
   * @brief Returns the relative deviations used in rest detection.
   *
   * Looking at those values can be useful to understand how rest detection is working and
   * which thresholds are suitable. The output array is filled with the last values for
   * gyroscope and accelerometer, relative to the threshold. In order for rest to be
   * detected, both values must stay below 1.
   *
   * @param out output array of size 2 for the relative rest deviations
   */
  void getRelativeRestDeviations(Scalar out[2]) const;
  /**
   * @brief Returns the norm of the currently accepted magnetic field reference.
   */
  Scalar getMagRefNorm() const;
  /**
   * @brief Returns the dip angle of the currently accepted magnetic field reference.
   */
  Scalar getMagRefDip() const;
  /**
   * @brief Overwrites the current magnetic field reference.
   * @param norm norm of the magnetic field reference
   * @param dip dip angle of the magnetic field reference
   */
  void setMagRef(Scalar norm, Scalar dip);

  /**
   * @brief Sets the time constant for accelerometer low-pass filtering.
   *
   * For more details, see Params<Scalar>.tauAcc.
   *
   * @param tauAcc time constant \f$\tau_\mathrm{acc}\f$ in seconds
   */
  void setTauAcc(Scalar tauAcc);
  /**
   * @brief Sets the time constant for the magnetometer update.
   *
   * For more details, see Params<Scalar>.tauMag.
   *
   * @param tauMag time constant \f$\tau_\mathrm{mag}\f$ in seconds
   */
  void setTauMag(Scalar tauMag);
  /**
   * @brief Enables/disabled gyroscope bias estimation during motion.
   */
  void setMotionBiasEstEnabled(bool enabled);
  /**
   * @brief Enables/disables rest detection and bias estimation during rest.
   */
  void setRestBiasEstEnabled(bool enabled);
  /**
   * @brief Enables/disables magnetic disturbance detection and rejection.
   */
  void setMagDistRejectionEnabled(bool enabled);
  /**
   * @brief Sets the current thresholds for rest detection.
   *
   * For details about the parameters, see Params<Scalar>.restThGyr and
   * Params<Scalar>.restThAcc.
   */
  void setRestDetectionThresholds(Scalar thGyr, Scalar thAcc);

  /**
   * @brief Returns the current parameters.
   */
  const Params<Scalar>& getParams() const;
  /**
   * @brief Returns the coefficients used by the algorithm.
   */
  const Coefficients<Scalar>& getCoeffs() const;
  /**
   * @brief Returns the current state.
   */
  const State<Scalar>& getState() const;
  /**
   * @brief Overwrites the current state.
   *
   * This method allows to set a completely arbitrary filter state and is intended for
   * debugging purposes. In combination with #getState, individual elements of the state
   * can be modified.
   *
   * @param state A State<Scalar> struct containing the new state
   */
  void setState(const State<Scalar>& new_state);
  /**
   * @brief Resets the state to the default values at initialization.
   *
   * Resetting the state is equivalent to creating a new instance of this class.
   */
  void resetState();

  /**
   * @brief Performs quaternion multiplication (\f$\mathbf{q}_\mathrm{out} = \mathbf{q}_1
   * \otimes \mathbf{q}_2\f$).
   */
  static void quatMultiply(const Scalar q1[4], const Scalar q2[4], Scalar out[4]);
  /**
   * @brief Calculates the quaternion conjugate (\f$\mathbf{q}_\mathrm{out} =
   * \mathbf{q}^*\f$).
   */
  static void quatConj(const Scalar q[4], Scalar out[4]);
  /**
   * @brief Sets the output quaternion to the identity quaternion
   * (\f$\mathbf{q}_\mathrm{out} =
   * \begin{bmatrix}1 & 0 & 0 & 0\end{bmatrix}\f$).
   */
  static void quatSetToIdentity(Scalar out[4]);
  /**
   * @brief Applies a heading rotation by the angle delta (in rad) to a quaternion.
   *
   * \f$\mathbf{q}_\mathrm{out} = \begin{bmatrix}\cos\frac{\delta}{2} & 0 & 0 &
   * \sin\frac{\delta}{2}\end{bmatrix} \otimes \mathbf{q}\f$
   */
  static void quatApplyDelta(Scalar q[4], Scalar delta, Scalar out[4]);
  /**
   * @brief Rotates a vector with a given quaternion.
   *
   * \f$\begin{bmatrix}0 & \mathbf{v}_\mathrm{out}\end{bmatrix} =
   * \mathbf{q} \otimes \begin{bmatrix}0 & \mathbf{v}\end{bmatrix} \otimes \mathbf{q}^*\f$
   */
  static void quatRotate(const Scalar q[4], const Scalar v[3], Scalar out[3]);
  /**
   * @brief Calculates the Euclidean norm of a vector.
   * @param vec pointer to an array of N elements
   * @param N number of elements
   */
  static Scalar norm(const Scalar vec[], size_t N);
  /**
   * @brief Normalizes a vector in-place.
   * @param vec pointer to an array of N elements that will be normalized
   * @param N number of elements
   */
  static void normalize(Scalar vec[], size_t N);
  /**
   * @brief Clips a vector in-place.
   * @param vec pointer to an array of N elements that will be clipped
   * @param N number of elements
   * @param min smallest allowed value
   * @param max largest allowed value
   */
  static void clip(Scalar vec[], size_t N, Scalar min, Scalar max);
  /**
   * @brief Calculates the gain for a first-order low-pass filter from the 1/e time
   * constant.
   *
   * \f$k = 1 - \exp\left(-\frac{T_\mathrm{s}}{\tau}\right)\f$
   *
   * The cutoff frequency of the resulting filter is \f$f_\mathrm{c} =
   * \frac{1}{2\pi\tau}\f$.
   *
   * @param tau time constant \f$\tau\f$ in seconds - use -1 to disable update (\f$k=0\f$)
   * or 0 to obtain unfiltered values (\f$k=1\f$)
   * @param Ts sampling time \f$T_\mathrm{s}\f$ in seconds
   * @return filter gain *k*
   */
  static Scalar gainFromTau(Scalar tau, Scalar Ts);
  /**
   * @brief Calculates coefficients for a second-order Butterworth low-pass filter.
   *
   * The filter is parametrized via the time constant of the dampened, non-oscillating
   * part of step response and the resulting cutoff frequency is \f$f_\mathrm{c} =
   * \frac{\sqrt{2}}{2\pi\tau}\f$.
   *
   * When \f$\tau < \frac{T_\mathrm{s}}{2}\f$ (which corresponds to \f$f_\mathrm{c}\f$
   * exceeding 90 % of the Nyquist frequency), a direct passthrough fallback is used to
   * prevent instability.
   *
   * @param tau time constant \f$\tau\f$ in seconds
   * @param Ts sampling time \f$T_\mathrm{s}\f$ in seconds
   * @param outB output array for numerator coefficients
   * @param outA output array for denominator coefficients (without \f$a_0=1\f$)
   */
  static void filterCoeffs(Scalar tau, Scalar Ts, double outB[3], double outA[2]);
  /**
   * @brief Calculates the initial filter state for a given steady-state value.
   * @param x0 steady state value
   * @param b numerator coefficients
   * @param a denominator coefficients (without \f$a_0=1\f$)
   * @param out output array for filter state
   */
  static void filterInitialState(Scalar x0, const double b[3], const double a[2],
                                 double out[2]);
  /**
   * @brief Adjusts the filter state when changing coefficients.
   *
   * This function assumes that the filter is currently in a steady state, i.e. the last
   * input values and the last output values are all equal. Based on this, the filter
   * state is adjusted to new filter coefficients so that the output does not jump.
   *
   * @param last_y last filter output values (array of size N)
   * @param N number of values in vector-valued signal
   * @param b_old previous numerator coefficients
   * @param a_old previous denominator coefficients (without \f$a_0=1\f$)
   * @param b_new new numerator coefficients
   * @param a_new new denominator coefficients (without \f$a_0=1\f$)
   * @param state filter state (array of size N*2, will be modified)
   */
  static void filterAdaptStateForCoeffChange(Scalar last_y[], size_t N,
                                             const double b_old[3], const double a_old[2],
                                             const double b_new[3], const double a_new[2],
                                             double state[]);
  /**
   * @brief Performs a filter step for a scalar value.
   * @param x input value
   * @param b numerator coefficients
   * @param a denominator coefficients (without \f$a_0=1\f$)
   * @param state filter state array (will be modified)
   * @return filtered value
   */
  static Scalar filterStep(Scalar x, const double b[3], const double a[2],
                           double state[2]);
  /**
   * @brief Performs filter step for vector-valued signal with averaging-based
   * initialization.
   *
   * During the first \f$\tau\f$ seconds, the filter output is the mean of the previous
   * samples. At \f$t=\tau\f$, the initial conditions for the low-pass filter are
   * calculated based on the current mean value and from then on, regular filtering with
   * the rational transfer function described by the coefficients b and a is performed.
   *
   * @param x input values (array of size N)
   * @param N number of values in vector-valued signal
   * @param tau filter time constant \f$\tau\f$ in seconds (used for initialization)
   * @param Ts sampling time \f$T_\mathrm{s}\f$ in seconds (used for initialization)
   * @param b numerator coefficients
   * @param a denominator coefficients (without \f$a_0=1\f$)
   * @param state filter state (array of size N*2, will be modified)
   * @param out output array for filtered values (size N)
   */
  static void filterVec(const Scalar x[], size_t N, Scalar tau, Scalar Ts,
                        const double b[3], const double a[2], double state[],
                        Scalar out[]);
  /**
   * @brief Sets a 3x3 matrix to a scaled version of the identity matrix.
   * @param scale value of diagonal elements
   * @param out output array of size 9 (3x3 matrix stored in row-major order)
   */
  static void matrix3SetToScaledIdentity(Scalar scale, Scalar out[9]);
  /**
   * @brief Performs 3x3 matrix multiplication (\f$\mathbf{M}_\mathrm{out} =
   * \mathbf{M}_1\mathbf{M}_2\f$).
   * @param in1 input 3x3 matrix \f$\mathbf{M}_1\f$ (stored in row-major order)
   * @param in2 input 3x3 matrix \f$\mathbf{M}_2\f$ (stored in row-major order)
   * @param out output 3x3 matrix \f$\mathbf{M}_\mathrm{out}\f$ (stored in row-major
   * order)
   */
  static void matrix3Multiply(const Scalar in1[9], const Scalar in2[9], Scalar out[9]);
  /**
   * @brief Performs 3x3 matrix multiplication after transposing the first matrix
   * (\f$\mathbf{M}_\mathrm{out} = \mathbf{M}_1^T\mathbf{M}_2\f$).
   * @param in1 input 3x3 matrix \f$\mathbf{M}_1\f$ (stored in row-major order)
   * @param in2 input 3x3 matrix \f$\mathbf{M}_2\f$ (stored in row-major order)
   * @param out output 3x3 matrix \f$\mathbf{M}_\mathrm{out}\f$ (stored in row-major
   * order)
   */
  static void matrix3MultiplyTpsFirst(const Scalar in1[9], const Scalar in2[9],
                                      Scalar out[9]);
  /**
   * @brief Performs 3x3 matrix multiplication after transposing the second matrix
   * (\f$\mathbf{M}_\mathrm{out} = \mathbf{M}_1\mathbf{M}_2^T\f$).
   * @param in1 input 3x3 matrix \f$\mathbf{M}_1\f$ (stored in row-major order)
   * @param in2 input 3x3 matrix \f$\mathbf{M}_2\f$ (stored in row-major order)
   * @param out output 3x3 matrix \f$\mathbf{M}_\mathrm{out}\f$ (stored in row-major
   * order)
   */
  static void matrix3MultiplyTpsSecond(const Scalar in1[9], const Scalar in2[9],
                                       Scalar out[9]);
  /**
   * @brief Calculates the inverse of a 3x3 matrix (\f$\mathbf{M}_\mathrm{out} =
   * \mathbf{M}^{-1}\f$).
   * @param in input 3x3 matrix \f$\mathbf{M}\f$ (stored in row-major order)
   * @param out output 3x3 matrix \f$\mathbf{M}_\mathrm{out}\f$ (stored in row-major
   * order)
   */
  static bool matrix3Inv(const Scalar in[9], Scalar out[9]);

 private:
  /**
   * @brief Calculates coefficients based on parameters and sampling rates.
   */
  void setup();

  /**
   * @brief Contains the current parameters.
   *
   * See #getParams. To set parameters, pass them to the constructor. Part of the
   * parameters can be changed with #setTauAcc, #setTauMag, #setMotionBiasEstEnabled,
   * #setRestBiasEstEnabled, #setMagDistRejectionEnabled, and #setRestDetectionThresholds.
   */
  Params<Scalar> params;
  /**
   * @brief Contains the current state.
   *
   * See #getState, #getState and #resetState.
   */
  State<Scalar> state;
  /**
   * @brief Contains the current coefficients (calculated in #setup).
   *
   * See #getCoeffs.
   */
  Coefficients<Scalar> coeffs;
};

}  // namespace VQF::detail

#include "VQFCore.tpp"

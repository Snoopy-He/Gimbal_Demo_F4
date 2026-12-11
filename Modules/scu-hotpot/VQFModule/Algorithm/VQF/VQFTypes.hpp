#pragma once

#include <concepts>

namespace VQF
{

template <std::floating_point Scalar>
struct Vector3
{
  Scalar x;
  Scalar y;
  Scalar z;
};

template <std::floating_point Scalar>
struct Quaternion
{
  Scalar w;
  Scalar x;
  Scalar y;
  Scalar z;
};

/**
 * @brief 陀螺仪新样本，单位为 rad/s。
 *
 * 三个分量必须是有限值，并使用与加速度计、磁力计相同的右手传感器坐标系。
 */
template <std::floating_point Scalar>
struct GyroscopeSample
{
  Vector3<Scalar> rad_per_second;
};

/**
 * @brief 加速度计新样本，单位为 m/s^2。
 *
 * 三个分量必须是有限值，并使用与其他传感器相同的右手传感器坐标系。
 * 全零样本按上游 VQF 语义被忽略。
 */
template <std::floating_point Scalar>
struct AccelerometerSample
{
  Vector3<Scalar> meters_per_second_squared;
};

/**
 * @brief 磁力计新样本。
 *
 * 磁场单位可任意选择，但同一数据流必须保持一致。三个分量必须是有限值，
 * 并使用与其他传感器相同的右手传感器坐标系。全零样本按上游语义被忽略。
 */
template <std::floating_point Scalar>
struct MagnetometerSample
{
  Vector3<Scalar> field;
};

template <std::floating_point Scalar>
struct Imu6Sample
{
  GyroscopeSample<Scalar> gyroscope;
  AccelerometerSample<Scalar> accelerometer;
};

template <std::floating_point Scalar>
struct Imu9Sample
{
  GyroscopeSample<Scalar> gyroscope;
  AccelerometerSample<Scalar> accelerometer;
  MagnetometerSample<Scalar> magnetometer;
};

/**
 * @brief 当前在线 VQF 估计快照。
 *
 * 三个四元数均为标量优先的 [w, x, y, z] 顺序。3D 使用任意 gyro 积分
 * 参考系；6D 的竖直轴由重力确定，但航向任意；9D 表示右手传感器坐标系
 * 相对于完整 ENU 参考系的姿态。
 */
template <std::floating_point Scalar>
struct Estimate
{
  Quaternion<Scalar> orientation_3d;
  Quaternion<Scalar> orientation_6d;
  Quaternion<Scalar> orientation_9d;
  Scalar heading_delta_radians;
  Vector3<Scalar> gyroscope_bias_rad_per_second;
  Scalar gyroscope_bias_uncertainty_rad_per_second;
  bool rest_detected;
  bool magnetic_disturbance_detected;
};

}  // namespace VQF

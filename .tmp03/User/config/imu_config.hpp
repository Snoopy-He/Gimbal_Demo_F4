#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
namespace drv
{
inline constexpr uint32_t kDebugPeriodMs = 20u; // 姿态观测变量更新周期，ms；不打印。
inline constexpr size_t kImuQueueDepth = 16u; // IMU 订阅队列容量，帧。
inline constexpr float kAccelFilterTauS = 0.20f; // 补偿后加速度慢低通时间常数，s（~0.8 Hz，抑制 120 rpm 2 Hz 底盘公转离心力）。
inline constexpr float kAccelDynEnvelopeTauS = 0.25f; // 加速度动态波动包络滤波时间常数，s。
inline constexpr float kStandardGravityMps2 = 9.80665f; // 杆臂向心加速度换算基准，m/s²。
// 参考工程的上电静止零偏校准；超时不使用猜测值。
inline constexpr bool kImuZeroCalibrationEnabled = true; // false 时沿用未扣零偏的数据。
static_assert(kImuZeroCalibrationEnabled, "IMU zero calibration is required for motor control");
inline constexpr uint32_t kImuZeroSamples = 1000u; // 连续合格陀螺仪样本数（1000 Hz 下约 1.0 s）。
inline constexpr uint32_t kImuZeroMinMs = 700u; // 静止采样窗口最短时间，ms。
inline constexpr uint32_t kImuZeroTimeoutMs = 10000u; // 首个陀螺仪样本后的超时，ms。
inline constexpr uint32_t kImuZeroMaxGapMs = 20u; // 样本间隔过长则重新采集，ms。
inline constexpr float kImuZeroAccelMinG = 0.95f, kImuZeroAccelMaxG = 1.05f; // 静止加速度模长范围，g。
inline constexpr float kImuZeroAccelSpreadG = 0.05f; // 窗口内加速度模长变化上限，g。
inline constexpr float kImuZeroGyroMaxRadS = 0.40f; // 2026-11-12 实测后的单样本上限，rad/s。
inline constexpr float kImuZeroGyroSpreadRadS = 0.70f; // 2026-11-12 实测后的三轴变化上限，rad/s。
inline constexpr float kImuZeroMeanMaxRadS = 0.01f; // 三轴零偏均值绝对值上限，rad/s。
static_assert(kImuZeroSamples > 0 && kImuZeroMinMs > 0 && kImuZeroTimeoutMs > kImuZeroMinMs && kImuZeroMaxGapMs > 0);
// 静止在线零偏慢跟踪：兜底冷机上电校准后升温到 44℃ 恒温平台产生的残余温漂；仅在严格静止时极慢生效。
inline constexpr bool kImuOnlineBiasEnabled = true;
inline constexpr float kImuOnlineBiasGyroMaxRadS = 0.03f; // 判定静止的角速度模长上限，rad/s。
inline constexpr float kImuOnlineBiasAccelDevMaxG = 0.025f; // 判定静止的加速度模长偏差上限，g。
inline constexpr float kImuOnlineBiasStillTimeS = 1.0f; // 连续静止满该时间后才开始跟踪，s。
inline constexpr float kImuOnlineBiasTauS = 30.0f; // 在线零偏慢跟踪时间常数，s。
inline constexpr float kImuOnlineBiasMaxTrimRadS = 0.02f; // 在线零偏最大修正幅值，rad/s。
static_assert(kImuOnlineBiasGyroMaxRadS > 0.0f && kImuOnlineBiasAccelDevMaxG > 0.0f &&
              kImuOnlineBiasStillTimeS > 0.0f && kImuOnlineBiasTauS > 0.0f &&
              kImuOnlineBiasMaxTrimRadS > 0.0f);

// ============================================================================
// IMU 安装与轴映射单一标定结构体（全工程唯一真相源，供后续 AI 读 CSV 直接更新）
// ----------------------------------------------------------------------------
// 1. 观测数据来源（EmberProbe 录制的 CSV，均为纯传感器原始坐标系）：
//    - imu_debug.gyro_x/y/z（扣零偏前原始角速度，rad/s）与 bias_x/y/z
//    - imu_debug.accel_x/y/z（加速度，g）
//    - imu_debug.q_w/x/y/z（传感器系四元数，未乘安装矩阵）
//    - imu_debug.pitch1_position/speed、yaw2_position/speed 及对应 *_timestamp_ms、*_valid
// 2. 坐标系与矩阵约定：
//    - 枪管坐标系采用右手 FLU：+X 向前、+Y 向左、+Z 向上。
//    - imu_to_gimbal 为 3x3 正交旋转矩阵 R（IMU -> 枪管），满足 v_gimbal = R * v_imu，
//      且必须满足 R^T * R = I、det(R) = +1。
//    - 视觉与观测使用的枪管->IMU 四元数由 R^T 在运行时首次调用自动派生并缓存，无需手工填写。
// 3. 换装 IMU 后的建议一次录制动作与拟合公式：
//    - 动作 A（水平静止 3 s）：确定静止重力方向与零偏基线。
//    - 动作 B（单动 pitch 全行程 + 单动 yaw 若干圈）：
//      由各轴角速度主方向和编码器速度比例拟合 imu_to_gimbal、encoder_pitch_axis、
//      encoder_yaw_axis_at_ref、encoder_*_physical_scale 与 encoder_pitch_ref_rad。
//    - 动作 C（底盘静止，云台 60~100 rpm 匀速转 3~5 圈，可选）：
//      匀速段满足 omega_dot ≈ 0，利用线性最小二乘求解 IMU 系 3D 杆臂 lever_arm_m（单位 m）：
//        a_meas - g_imu = (1 / 9.80665) * (omega x (omega x r_imu)) = (1 / 9.80665) * [omega]_x^2 * r_imu
//      暂未录制动作 C 时保持 lever_arm_m = {0.0f, 0.0f, 0.0f}。
// ============================================================================
struct ImuCalibrationConfig
{
  std::array<std::array<float, 3>, 3> imu_to_gimbal; // IMU -> 枪管坐标（X前、Y左、Z上）旋转矩阵。
  std::array<float, 3> lever_arm_m; // IMU 芯片中心相对云台旋转中心的 3D 位移（IMU 坐标系），m。
  std::array<float, 3> encoder_pitch_axis; // pitch1 编码器正向在 IMU 坐标系中的单位转轴。
  std::array<float, 3> encoder_yaw_axis_at_ref; // 参考俯仰角下 yaw2 编码器正向在 IMU 坐标系中的单位转轴。
  float encoder_pitch_physical_scale; // 物理角 / pitch1 编码器角比例。
  float encoder_yaw_physical_scale; // 物理角 / yaw2 编码器角比例。
  float encoder_pitch_ref_rad; // 标定参考 pitch1 编码器角，rad。
  float encoder_pitch_min_rad; // 投影限幅 pitch1 编码器下限，rad。
  float encoder_pitch_max_rad; // 投影限幅 pitch1 编码器上限，rad。
};

// 2026-11-24 CSV 重标定旋转与轴映射；2026-11-28 CSV（126 rpm 正反高速段）拟合 yaw 垂直杆臂。
inline constexpr ImuCalibrationConfig kImuCalibration{
    .imu_to_gimbal = {{
        {0.931222686f, 0.013618041f, -0.364196179f},
        {0.046413458f, 0.986733609f, 0.155571769f},
        {0.361483193f, -0.161775565f, 0.918236662f}}},
    .lever_arm_m = {-0.07605f, 0.00367f, -0.00641f},
    .encoder_pitch_axis = {-0.020284082f, -0.996174070f, -0.085004577f},
    .encoder_yaw_axis_at_ref = {-0.053103032f, -0.088344520f, 0.994673471f},
    .encoder_pitch_physical_scale = 1.121834524f,
    .encoder_yaw_physical_scale = 0.987032466f,
    .encoder_pitch_ref_rad = -1.671434879f,
    .encoder_pitch_min_rad = -1.720f,
    .encoder_pitch_max_rad = -0.990f};

static_assert(kImuCalibration.encoder_pitch_physical_scale > 0.0f &&
              kImuCalibration.encoder_yaw_physical_scale > 0.0f &&
              kImuCalibration.encoder_pitch_min_rad < kImuCalibration.encoder_pitch_max_rad);

// 观测与控制滤波解耦：观测低通保持平滑，控制低通保持高带宽以减小速度环相位滞后。
inline constexpr float kGyroLpfHz = 10.0f; // 调试观测用角速度低通截止频率，Hz（仅 ::imu.gyro_*）。
inline constexpr float kControlGyroLpfHz = 60.0f; // 速度闭环专用角速度低通截止频率，Hz（可按 30->50->60->80 分档调参）。
inline constexpr float kSpeedDerivativeLpfHz = 40.0f; // 速度环微分项独立低通截止频率，Hz（启用 speed_kd 时抑制高频噪声）。
static_assert(kGyroLpfHz > 0.0f && kControlGyroLpfHz > 0.0f && kSpeedDerivativeLpfHz > 0.0f);
// 仅姿态角观测，不改变四元数和速度闭环；过长断采后重新起滤。
inline constexpr float kAttitudeObservationLpfHz = 10.0f; // 姿态角观测低通截止频率，Hz；不改变四元数。
inline constexpr uint32_t kAttitudeObservationResetMs = 100u; // 姿态观测断采后重新起滤阈值，ms。
static_assert(kAttitudeObservationLpfHz > 0.0f && kAttitudeObservationResetMs > kDebugPeriodMs);
// 姿态解算自适应重力校正参数（不是电机重力补偿）：慢重力带宽 + 三重连续权重抗小陀螺与急加速。
inline constexpr float kGravityGain = 0.25f; // 静止基准重力校正增益（时间常数 ~4 s）。
inline constexpr float kGravityAccelDevFullG = 0.03f; // 慢低通加速度模长偏差 <= 此值时模长权重为 1，g。
inline constexpr float kGravityAccelDevZeroG = 0.15f; // 慢低通加速度模长偏差 >= 此值时模长权重降为 0，g。
inline constexpr float kGravityGyroFullRadS = 0.8f; // 云台角速度 <= 此值时角速度权重为 1，rad/s。
inline constexpr float kGravityGyroMinRadS = 2.5f; // 云台角速度 >= 此值时角速度权重降到下限，rad/s。
inline constexpr float kGravityGyroMinWeight = 0.10f; // 高速旋转时的角速度权重下限。
inline constexpr float kGravityDynFullG = 0.05f; // 加速度动态波动包络 <= 此值时波动权重为 1，g。
inline constexpr float kGravityDynMinG = 0.25f; // 加速度动态波动包络 >= 此值时波动权重降到下限，g。
inline constexpr float kGravityDynMinWeight = 0.15f; // 持续 2 Hz 公转晃动时保留的微弱重力纠偏下限，防长时漂移。
static_assert(kAccelFilterTauS > 0.0f && kAccelDynEnvelopeTauS > 0.0f && kGravityGain >= 0.0f &&
              kGravityAccelDevFullG >= 0.0f && kGravityAccelDevZeroG > kGravityAccelDevFullG &&
              kGravityGyroFullRadS >= 0.0f && kGravityGyroMinRadS > kGravityGyroFullRadS &&
              kGravityGyroMinWeight >= 0.0f && kGravityGyroMinWeight <= 1.0f &&
              kGravityDynFullG >= 0.0f && kGravityDynMinG > kGravityDynFullG &&
              kGravityDynMinWeight >= 0.0f && kGravityDynMinWeight <= 1.0f);
inline constexpr float kRadToDeg = 57.2957795f; // 弧度转角度倍率。

 }

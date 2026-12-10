#include "imu.hpp"
#include <algorithm>
#include <cmath>

namespace imu {
namespace {

bool IsFinite(float value) {
    return std::isfinite(value);
}

VQF::Vector3<float> RotateToEarth(const VQF::Quaternion<float>& q,
                                  const VQF::Vector3<float>& v) {
    VQF::Vector3<float> out;
    const float tx = 2.0f * (q.y * v.z - q.z * v.y);
    const float ty = 2.0f * (q.z * v.x - q.x * v.z);
    const float tz = 2.0f * (q.x * v.y - q.y * v.x);
    out.x = v.x + q.w * tx + (q.y * tz - q.z * ty);
    out.y = v.y + q.w * ty + (q.z * tx - q.x * tz);
    out.z = v.z + q.w * tz + (q.x * ty - q.y * tx);
    return out;
}

}  // namespace

IMU_C::IMU_C(const char* topic_name)
    : subscriber_(topic_name, queue_) {
    ASSERT(topic_name != nullptr);
}

bool IMU_C::IsValid(const VqfOutput<float>& output) {
    const auto& q = output.orientation_6d;
    const float norm_squared = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    return IsFinite(q.w) && IsFinite(q.x) && IsFinite(q.y) && IsFinite(q.z) &&
           IsFinite(norm_squared) && norm_squared > 1.0e-12f;
}

bool IMU_C::Update(uint32_t now_ms) {
    bool updated = false;
    VqfOutput<float> candidate{};
    while (queue_.Pop(candidate) == LibXR::ErrorCode::OK) {
        if (!IsValid(candidate)) {continue;}
        latest_ = candidate;
        last_update_ms_ = now_ms;
        has_output_ = true;
        updated = true;
    }

    if (updated){
        const auto& q = latest_.orientation_6d;
        const float sin_pitch = std::clamp(
        2.0f * (q.w * q.y - q.z * q.x), -1.0f, 1.0f);

        EulerAngles_.Roll_Angle = std::atan2(
            2.0f * (q.w * q.x + q.y * q.z),
            1.0f - 2.0f * (q.x * q.x + q.y * q.y));
        EulerAngles_.Pitch_Angle = std::asin(sin_pitch);
        EulerAngles_.Yaw_Angle = std::atan2(
            2.0f * (q.w * q.z + q.x * q.y),
            1.0f - 2.0f * (q.y * q.y + q.z * q.z));

                const VQF::Vector3<float> omega_e = RotateToEarth(
            q, latest_.bias_corrected_angular_velocity_sensor_rad_per_second);

        const float sin_yaw = std::sin(EulerAngles_.Yaw_Angle);
        const float cos_yaw = std::cos(EulerAngles_.Yaw_Angle);
        const float cos_pitch =
            std::sqrt(std::max(0.0f, 1.0f - sin_pitch * sin_pitch));

        EulerAngles_.Yaw_Speed = omega_e.z;
        EulerAngles_.Pitch_Speed = -sin_yaw * omega_e.x + cos_yaw * omega_e.y;
        EulerAngles_.Roll_Speed = cos_pitch * cos_yaw * omega_e.x +
                                  cos_pitch * sin_yaw * omega_e.y -
                                  sin_pitch * omega_e.z;
    }

    return updated;
}

}  // namespace imu
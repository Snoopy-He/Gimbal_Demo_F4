// 四次力矩补偿：pitch 按角度双向拟合，yaw 按角速度拟合。
#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace drv
{
enum class CompensationInput { Position, Velocity };

struct CompensationConfig
{
  CompensationInput input;
  bool enabled;
  std::array<float, 5> coefficients; // 从四次项到常数项。
  std::array<float, 5> reverse_coefficients; // pitch 反方向，yaw 不使用。
  float minimum; // 拟合输入下限：pitch rad，yaw rad/s。
  float maximum; // 拟合输入上限：pitch rad，yaw rad/s。
  float transition_speed; // pitch 正反方向平滑过渡速度，rad/s。
  float torque_limit; // 补偿力矩上限，Nm。
  float torque_slew; // 补偿力矩变化率，Nm/s。
};

class TorqueCompensation
{
 public:
  explicit TorqueCompensation(const CompensationConfig& config) : config_(&config) {}

  bool Valid(float total_torque_limit) const
  {
    const auto& c = *config_;
    if (!c.enabled) return true;
    const bool valid_type = c.input == CompensationInput::Position ||
                            c.input == CompensationInput::Velocity;
    const auto finite = [](float v) { return std::isfinite(v); };
    return valid_type && std::isfinite(total_torque_limit) && total_torque_limit > 0 &&
        finite(c.minimum) && finite(c.maximum) && c.minimum < c.maximum &&
        finite(c.torque_limit) && c.torque_limit > 0 && c.torque_limit <= total_torque_limit &&
        finite(c.torque_slew) && c.torque_slew > 0 &&
        (c.input != CompensationInput::Position ||
         (finite(c.transition_speed) && c.transition_speed > 0 &&
          std::all_of(c.reverse_coefficients.begin(), c.reverse_coefficients.end(), finite))) &&
        std::all_of(c.coefficients.begin(), c.coefficients.end(), finite);
  }

  float Update(float position_rad, float velocity_rad_s, float target_velocity_rad_s, float dt)
  {
    const auto& c = *config_;
    if (!c.enabled || !std::isfinite(position_rad) || !std::isfinite(velocity_rad_s) ||
        !std::isfinite(target_velocity_rad_s) || !std::isfinite(dt) || dt <= 0 || dt > .02f)
    { Reset(); return 0.0f; }
    const float input = std::clamp(c.input == CompensationInput::Position
        ? position_rad : velocity_rad_s, c.minimum, c.maximum);
    float wanted = Polynomial(c.coefficients, input);
    if (c.input == CompensationInput::Position)
    {
      const float reverse = Polynomial(c.reverse_coefficients, input);
      const float v = std::clamp(target_velocity_rad_s / c.transition_speed, -1.0f, 1.0f);
      const float blend = .5f * v * (3.0f - v * v);
      wanted = .5f * (wanted + reverse) + .5f * (wanted - reverse) * blend;
    }
    if (!std::isfinite(wanted)) { Reset(); return 0.0f; }
    wanted = std::clamp(wanted, -c.torque_limit, c.torque_limit);
    const float step = c.torque_slew * dt;
    output_ = std::clamp(wanted, output_ - step, output_ + step);
    return output_;
  }

  void Reset() { output_ = 0.0f; }

 private:
  static float Polynomial(const std::array<float, 5>& coefficients, float x)
  {
    float result = 0.0f;
    for (float coefficient : coefficients) result = result * x + coefficient;
    return result;
  }
  const CompensationConfig* config_;
  float output_ = 0.0f;
};
}

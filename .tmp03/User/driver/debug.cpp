// EmberProbe 标量观测更新与运行日志静默处理，不接受终端指令。
#include "driver/debug.hpp"
#include "driver/imu.hpp"
#include "driver/imu_observation.hpp"
#include "config/imu_config.hpp"
#include "serialized_service.hpp"
#include <cmath>
#include <algorithm>
#include <type_traits>

extern "C"
{
volatile ImuObservation imu{};
}

namespace drv
{
namespace
{
uint32_t g_orientation_observation_ms = 0u;
bool g_orientation_observation_valid = false;
AngleLowPass g_roll_filter{kAttitudeObservationLpfHz};
AngleLowPass g_pitch_filter{kAttitudeObservationLpfHz};
AngleLowPass g_yaw_filter{kAttitudeObservationLpfHz};
}

void MuteRuntimeOutput(LibXR::WritePort& port)
{
  // 保留非阻塞队列完成语义；不发送日志，也不创建命令解释器。
  static LibXR::SerializedService service;
  port = +[](LibXR::WritePort& output, bool in_isr) {
    service.Invoke(1u, in_isr, [&output](uint32_t, bool callback_in_isr) {
      while (true)
      {
        auto queue = output.GetWriteQueue(callback_in_isr);
        if (queue.Empty()) break;
        (void)queue.PopWithWriter(queue.AvailableSize(),
            [](const uint8_t*, size_t first_size, const uint8_t*, size_t second_size) {
              return first_size + second_size;
            });
      }
    });
  };
}

void UpdateImuObservation(float w, float x, float y, float z)
{
  const auto angles = QuaternionToEulerDeg(w, x, y, z);
  const uint32_t now_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
  const uint32_t elapsed = now_ms - g_orientation_observation_ms;
  if (!angles.valid || !g_orientation_observation_valid || elapsed >= kAttitudeObservationResetMs)
  {
    g_roll_filter.Reset();
    g_pitch_filter.Reset();
    g_yaw_filter.Reset();
  }
  if (!angles.valid)
  {
    g_orientation_observation_valid = false;
    return;
  }
  const float dt = elapsed * .001f;
  ::imu.roll = g_roll_filter.Update(angles.roll, dt);
  ::imu.pitch = g_pitch_filter.Update(angles.pitch, dt);
  ::imu.yaw = g_yaw_filter.Update(angles.yaw, dt);
  g_orientation_observation_ms = now_ms;
  g_orientation_observation_valid = true;
  // 仅更新观测变量，不向 RTT 连续打印姿态角。
}
}

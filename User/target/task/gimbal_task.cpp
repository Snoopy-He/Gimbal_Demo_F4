#include "gimbal_task.hpp"

#include <cstdint>

#include "gimbal.hpp"
#include "imu.hpp"
#include "libxr.hpp"
#include "libxr_time.hpp"
#include "stdio.hpp"
#include "thread.hpp"

namespace task {
namespace {

LibXR::Thread gimbal_thread;

void GimbalTask(void*) {
    gimbal::Gimbal gimbal;
    LibXR::Thread::Sleep(2000);
    while (!gimbal.Gimbal_Init(
        static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()))) {
        LibXR::Thread::Sleep(1);
    }
    uint32_t last_print_ms = 0;

    while (true) {
        auto loop_start = LibXR::Timebase::GetMilliseconds();
        const uint32_t now_ms = static_cast<uint32_t>(loop_start);
        gimbal.Gimbal_Loop(now_ms); 

        if (now_ms - last_print_ms >= 50) {
            last_print_ms = now_ms;

            const imu::eulerangles* euler = gimbal.GetEulerAngles();
            const motor::Feedback* pitch = gimbal.GetPitchFeedback();
            const motor::Feedback* yaw = gimbal.GetYawFeedback();

            if (euler != nullptr && pitch != nullptr) {
                const double yaw_angle = static_cast<double>(euler->Yaw_Angle) * 180/3.14;
                const double pitch_angle = static_cast<double>(euler->Pitch_Angle) * 180/3.14;

                LibXR::STDIO::Printf<"%8.2f,%8.2f\r\n">(
                    yaw_angle,pitch_angle);
            }
        }

        LibXR::Thread::SleepUntil(loop_start, 1);
    }
}
}

void StartGimbalTask() {
    gimbal_thread.Create(
        static_cast<void*>(nullptr),
        GimbalTask,
        "gimbal_task",
        2048,
        LibXR::Thread::Priority::HIGH);
}

}  // namespace task

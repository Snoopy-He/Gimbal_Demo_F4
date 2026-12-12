#include "gimbal_task.hpp"

#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>

#include "gimbal.hpp"
#include "libxr.hpp"
#include "libxr_time.hpp"
#include "stdio.hpp"
#include "thread.hpp"

namespace task {
namespace {

LibXR::Thread gimbal_thread;

void PrintEncoderAngles(const gimbal::Gimbal& gimbal) {
    const auto degrees = [](const motor::Feedback* feedback) {
        return feedback && feedback->Online
            ? feedback->Angle * (180.0f / std::numbers::pi_v<float>)
            : std::numeric_limits<float>::quiet_NaN();
    };
    LibXR::STDIO::Printf<"ENC deg: yaw=%.2f pitch=%.2f\r\n">(
        degrees(gimbal.GetYawFeedback()), degrees(gimbal.GetPitchFeedback()));
}

void PrintMotorCommands(const gimbal::Gimbal& gimbal) {
    if (gimbal.GetYawFeedback() == nullptr || gimbal.GetPitchFeedback() == nullptr) {
        return;
    }
    LibXR::STDIO::Printf<"CMD Nm: yaw=%.4f pitch=%.4f\r\n">(
        gimbal.GetYawCommandTorque(), gimbal.GetPitchCommandTorque());
}

void GimbalTask(void*) {
    std::unique_ptr<gimbal::Gimbal> gimbal;
    const uint32_t start_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    uint32_t last_print_ms = start_ms;
    const auto finish_period = [&](auto loop_start) {
        const uint32_t now_ms = static_cast<uint32_t>(loop_start);
        if (gimbal && now_ms - last_print_ms >= 50U) {
            last_print_ms = now_ms;
            //PrintEncoderAngles(*gimbal);
            PrintMotorCommands(*gimbal);
        }
        LibXR::Thread::SleepUntil(loop_start, 1);
    };

    bool initialized = false;
    while (!initialized) {
        const auto loop_start = LibXR::Timebase::GetMilliseconds();
        const uint32_t now_ms = static_cast<uint32_t>(loop_start);
        if (now_ms - start_ms >= 2000U &&
            LibXR::Topic::Find("/remote") != nullptr &&
            LibXR::Topic::Find("vqf_output") != nullptr) {
            if (!gimbal) gimbal = std::make_unique<gimbal::Gimbal>();
            initialized = gimbal->Gimbal_Init(now_ms);
        }
        finish_period(loop_start);
    }

    while (true) {
        const auto loop_start = LibXR::Timebase::GetMilliseconds();
        gimbal->Gimbal_Loop(static_cast<uint32_t>(loop_start));
        finish_period(loop_start);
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

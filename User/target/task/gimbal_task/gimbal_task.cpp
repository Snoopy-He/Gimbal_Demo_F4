#include "gimbal_task.hpp"

#include <cstdint>
#include <memory>

#include "gimbal.hpp"
#include "imu.hpp"
#include "libxr.hpp"
#include "libxr_time.hpp"
#include "stdio.hpp"
#include "thread.hpp"

namespace task {
namespace {

LibXR::Thread gimbal_thread;

// Subscribe independently so missing motor feedback cannot block IMU output.
void PrintIMUAngles(uint32_t now_ms) {
    static uint32_t last_print_ms = 0;
    static uint32_t last_sample_ms = 0;
    static bool received = false;
    // QueuedSubscriber waits indefinitely for its topic in its constructor.
    // Check first so a blocked module startup cannot silence this task.
    if (LibXR::Topic::Find("vqf_output") == nullptr) {
        if (now_ms - last_print_ms >= 50U) {
            last_print_ms = now_ms;
            LibXR::STDIO::Printf<"IMU: waiting for VQF topic\r\n">();
        }
        return;
    }
    static imu::IMU_C print_imu;
    if (print_imu.Update(now_ms)) {
        received = true;
        last_sample_ms = now_ms;
    }
    if (now_ms - last_print_ms < 50U) return;
    last_print_ms = now_ms;

    if (!received) {
        LibXR::STDIO::Printf<"IMU: waiting for data\r\n">();
        return;
    }
    if (now_ms - last_sample_ms > 100U) {
        LibXR::STDIO::Printf<"IMU: data timeout\r\n">();
        return;
    }
    constexpr float kRadToDeg = 57.2957795f;
    const auto& euler = print_imu.GetEulerAngles();
    // Degrees, in yaw / pitch / roll order. Keep the line within the UART buffer.
    LibXR::STDIO::Printf<"IMU: %7.2f,%7.2f,%7.2f\r\n">(
        euler.Yaw_Angle * kRadToDeg,
        euler.Pitch_Angle * kRadToDeg,
        euler.Roll_Angle * kRadToDeg);
}

void PrintMotorStatus(uint32_t now_ms, const gimbal::Gimbal* gimbal, bool running) {
    static uint32_t last_print_ms = 0;
    if (now_ms - last_print_ms < 1000U) return;
    last_print_ms = now_ms;
    if (gimbal == nullptr) {
        LibXR::STDIO::Printf<"GIMBAL: waiting for startup topics\r\n">();
        return;
    }
    const auto* yaw = gimbal->GetYawFeedback();
    const auto* pitch = gimbal->GetPitchFeedback();
    LibXR::STDIO::Printf<"GIMBAL: run=%u yaw=%u pitch=%u en=%u st=0x%x\r\n">(
        static_cast<unsigned>(running),
        static_cast<unsigned>(yaw != nullptr && yaw->Online),
        static_cast<unsigned>(pitch != nullptr && pitch->Online),
        static_cast<unsigned>(pitch != nullptr && pitch->Enabled),
        static_cast<unsigned>(pitch != nullptr ? pitch->DM_Status : 0xff));
}

void GimbalTask(void*) {
    std::unique_ptr<gimbal::Gimbal> gimbal;
    const uint32_t start_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    bool initialized = false;
    uint32_t last_pid_print_ms = start_ms;
    while (true) {
        auto loop_start = LibXR::Timebase::GetMilliseconds();
        const uint32_t now_ms = static_cast<uint32_t>(loop_start);
        PrintIMUAngles(now_ms);
        if (initialized) {
            gimbal->Gimbal_Loop(now_ms);
        } else if (now_ms - start_ms >= 2000U &&
                   LibXR::Topic::Find("/remote") != nullptr &&
                   LibXR::Topic::Find("vqf_output") != nullptr) {
            if (!gimbal) gimbal = std::make_unique<gimbal::Gimbal>();
            initialized = gimbal->Gimbal_Init(now_ms);
        }

        PrintMotorStatus(now_ms, gimbal.get(), initialized);
        if (now_ms - last_pid_print_ms >= 50U) {
            last_pid_print_ms = now_ms;
            if (initialized) {
                LibXR::STDIO::Printf<"PITCH PID: out=%7.4f cmd=%7.4f Nm\r\n">(
                    gimbal->GetPitchPIDOutput(), gimbal->GetPitchCommandTorque());
            } else {
                LibXR::STDIO::Printf<"PITCH PID: waiting for initialization\r\n">();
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

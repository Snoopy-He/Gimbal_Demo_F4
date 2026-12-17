#include "shoot_task.hpp"

#include <cstdint>
#include <limits>
#include <memory>

#include "libxr_time.hpp"
#include "shoot.hpp"
#include "stdio.hpp"
#include "thread.hpp"

namespace task {
namespace {

LibXR::Thread shoot_thread;

void PrintFrictionStatus(const shoot::Shoot_C& shoot) {
    const auto& fric = shoot.GetFric();
    const auto& feedback = fric.GetLeftFeedback();
    const float rpm = feedback.Online
        ? feedback.Speed / fric::Fric_C::kRpmToRadPerSec
        : std::numeric_limits<float>::quiet_NaN();
    LibXR::STDIO::Printf<"%.3f,%.3f,%u\r\n">(fric.GetLeftTorqueCommand(), rpm, static_cast<unsigned>(feedback.Online));
}

void PrintRammStatus(const shoot::Shoot_C& shoot) {
    const auto& ramm = shoot.GetRammer();
    const auto& feedback = ramm.GetFeedback();
    const float target = ramm.GetTargetAngle();
    const float rpm = feedback.Online
        ? feedback.Speed / fric::Fric_C::kRpmToRadPerSec
        : std::numeric_limits<float>::quiet_NaN();
    LibXR::STDIO::Printf<"%u,%.4f,%.4f,%.4f\r\n">(
        static_cast<unsigned>(ramm.GetState()),
        target,
        feedback.Angle,
        ramm.GetTorqueCommand());
}

void PrintFricSpeed(const shoot::Shoot_C& shoot) {
    const auto& fric = shoot.GetFric();
    const auto& feedback = fric.GetLeftFeedback();
    const float target = fric.GetTargetSpeed();
    const float actual = feedback.Online
        ? feedback.Speed
        : std::numeric_limits<float>::quiet_NaN();
    LibXR::STDIO::Printf<"%.3f,%.3f\r\n">(target, actual);
}

void ShootTask(void*) {
    LibXR::Thread::Sleep(2000);
    auto shoot = std::make_unique<shoot::Shoot_C>();
    for (;;) {                       // 等两根摩擦轮 + 拨弹盘都上线
        if (shoot->Shoot_Init(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()))) break;
        LibXR::Thread::Sleep(5);
    }
    uint32_t last_print_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    while (true) {
        auto loop_start = LibXR::Timebase::GetMilliseconds();
        const uint32_t now_ms = static_cast<uint32_t>(loop_start);
        shoot->Shoot_Loop(now_ms);
        if (now_ms - last_print_ms >= 20U) {
            last_print_ms = now_ms;
            //PrintFricSpeed(*shoot);
        }
        LibXR::Thread::SleepUntil(loop_start, 1);
    }
}

}  // namespace

void StartShootTask() {
    shoot_thread.Create(
        static_cast<void*>(nullptr),
        ShootTask,
        "shoot_task",
        2048,
        LibXR::Thread::Priority::HIGH);
}

}  // namespace task

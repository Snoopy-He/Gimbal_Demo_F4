#include "vision_task.hpp"

#include <cstdint>
#include <memory>

#include "libxr_time.hpp"
#include "thread.hpp"
#include "vision.hpp"

namespace task
{
namespace
{

LibXR::Thread vision_thread;

void VisionTask(LibXR::UART* usb_uart)
{
  auto vision = std::make_unique<vision::Vision_C>(*usb_uart);
  vision->Init(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()));

  while (true)
  {
    auto loop_start = LibXR::Timebase::GetMilliseconds();
    vision->Loop(static_cast<uint32_t>(loop_start));
    LibXR::Thread::SleepUntil(loop_start, 1);
  }
}

}  // namespace

void StartVisionTask(LibXR::UART& usb_uart)
{
  vision_thread.Create(&usb_uart, VisionTask, "vision_task", 2048,
                       LibXR::Thread::Priority::MEDIUM);
}

}  // namespace task

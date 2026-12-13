#include "boot.h"
#include "app_main.h"
#include "libxr.hpp"
namespace
{
LibXR::Thread g_boot_thread;
void BootThreadEntry(void*)
{
  app_main();
  for (;;) LibXR::Thread::Sleep(UINT32_MAX);
}
}
extern "C" void boot_start(void)
{
  // 硬件对象位于 app_main 栈，启动线程必须常驻。
  g_boot_thread.Create(static_cast<void*>(nullptr), BootThreadEntry, "boot", 8192u,
                       LibXR::Thread::Priority::HIGH);
}

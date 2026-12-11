#pragma once

#include <cstdlib>

#include "libxr_assert.hpp"

/// 把 `REQUIRE` 失败转成确定性进程退出，供 gtest death test 断言。
///
/// `libxr_fatal_error` 本身是 `while (!stop)` 死循环且永不返回，注册的回调在循环内
/// 被反复调用。`_Exit` 不返回，因此循环没有机会转第二圈，death test 能拿到稳定的
/// 退出码，而不是超时。
namespace FatalExit
{
/// REQUIRE 失败时的退出码 / Exit code on REQUIRE failure
inline constexpr int CODE = 42;

/// 安装回调。必须在被测的 REQUIRE 触发之前调用，通常写在 death test 的子进程体内。
inline void Install()
{
  LibXR::Assert::RegisterFatalErrorCallback(LibXR::Assert::FatalCallback::Create(
      // Callback 要求的签名为 (bool in_isr, BoundArgType, Args...)
      [](bool, void*, const char*, uint32_t) { std::_Exit(CODE); },
      static_cast<void*>(nullptr)));
}
}  // namespace FatalExit

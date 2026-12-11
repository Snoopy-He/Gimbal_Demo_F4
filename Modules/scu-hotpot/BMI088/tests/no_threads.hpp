#pragma once
#include "thread.hpp"
class BMI088;
// Tests step the same acquisition function as the production thread. Suppress
// only this thread's start, in both test translation units, without changing ABI.
template <> inline void LibXR::Thread::Create<BMI088*>(BMI088*, void (*)(BMI088*),
    const char*, std::size_t, LibXR::Thread::Priority) {}

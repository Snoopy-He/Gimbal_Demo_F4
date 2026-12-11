#pragma once

#include <concepts>
#include <cstddef>
#include <type_traits>

#include "spsc_queue.hpp"

namespace Module::Remote
{
template <typename T>
concept Remote = requires(T& t, LibXR::SPSCQueue<std::byte>& queue) {
  typename T::ProcessedType;

  { t.SBUSToRC(queue) } -> std::same_as<typename T::ProcessedType>;
  { t.GetProcessedData() } -> std::same_as<typename T::ProcessedType>;
} && std::same_as<std::remove_cv_t<decltype(T::FrameSize)>, std::size_t> && requires {
  typename std::integral_constant<std::size_t, T::FrameSize>;
};
}  // namespace Module::Remote

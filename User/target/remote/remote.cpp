#include "remote.hpp"

#include <algorithm>
#include <cmath>

namespace remote {

template <typename Decoder>
Remote_C<Decoder>::Remote_C(const char* topic_name, uint32_t timeout_ms)
    : queue_(8), subscriber_(topic_name, queue_), timeout_ms_(timeout_ms) {
    ASSERT(topic_name != nullptr);
    ASSERT(timeout_ms_ > 0);
}

template <typename Decoder>
float Remote_C<Decoder>::Normalize(int16_t channel) {    //将遥控器的通道值归一化到[-1, 1]范围内
    constexpr int16_t kChannelRange = 660;
    constexpr int16_t kDeadzone = 5;
    const int16_t bounded = std::clamp<int16_t>(channel, -kChannelRange, kChannelRange);
    if (std::abs(static_cast<int>(bounded)) < kDeadzone) {
        return 0.0f;
    }
    return static_cast<float>(bounded) / kChannelRange;
}

template <typename Decoder>
bool Remote_C<Decoder>::Update(uint32_t now_ms) {
    Data next{};
    while (queue_.Pop(next) == LibXR::ErrorCode::OK) {
        latest_ = next;
        last_receive_ms_ = now_ms;
        received_ = true;
    }

    if (!received_ || now_ms - last_receive_ms_ > timeout_ms_) {
        RemoteInput_ = {};
        return false;
    }

    if constexpr (std::is_same_v<Decoder, Module::Remote::DT7::Remote>) {
        this->RemoteInput_.ch[0] = Normalize(latest_.rc.ch[0]);
        RemoteInput_.ch[1] = Normalize(latest_.rc.ch[1]);
        RemoteInput_.ch[2] = Normalize(latest_.rc.ch[2]);
        RemoteInput_.ch[3] = Normalize(latest_.rc.ch[3]);
    } else if constexpr (std::is_same_v<Decoder, Module::Remote::ET08A::Remote>) {
        RemoteInput_.ch[0] = Normalize(latest_.rc.ch[0]);
        RemoteInput_.ch[1] = Normalize(latest_.rc.ch[1]);
        RemoteInput_.ch[2] = Normalize(latest_.rc.ch[2]);
        RemoteInput_.ch[3] = Normalize(latest_.rc.ch[3]);
    }

    RemoteInput_.s[0] = static_cast<int16_t>(latest_.rc.s[0]);
    RemoteInput_.s[1] = static_cast<int16_t>(latest_.rc.s[1]);
    return true;
}


template class Remote_C<Module::Remote::DT7::Remote>;
template class Remote_C<Module::Remote::ET08A::Remote>;

}  // namespace remote



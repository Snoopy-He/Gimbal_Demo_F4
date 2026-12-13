#pragma once

#include <cstdint>
#include <type_traits>
#include "Details/DT7/DT7.hpp"
#include "Details/ET08A/ET08A.hpp"
#include "libxr_def.hpp"
#include "spsc_queue.hpp"
#include "topic.hpp"

namespace remote {

struct RemoteInput {
    float ch[5] = {};
    int16_t s[2] = {};  // Decoder switch values; DT7 S1 is s[0].
};

template <typename Decoder>
class Remote_C {
public:
    explicit Remote_C(const char* topic_name = "/remote", uint32_t timeout_ms = 100);

    // Drain queued frames and return normalized stick inputs. Stale input is zeroed.
    bool Update(uint32_t now_ms);
    const RemoteInput& GetRemote() const {
        return RemoteInput_;
    }

private:
    using Data = typename Decoder::ProcessedType;

    static float Normalize(int16_t channel);

    LibXR::SPSCQueue<Data> queue_;
    LibXR::Topic::QueuedSubscriber subscriber_;
    Data latest_{};
    RemoteInput RemoteInput_{};
    uint32_t last_receive_ms_ = 0;
    uint32_t timeout_ms_;
    bool received_ = false;
};

extern template class Remote_C<Module::Remote::DT7::Remote>;
extern template class Remote_C<Module::Remote::ET08A::Remote>;

}  // namespace remote



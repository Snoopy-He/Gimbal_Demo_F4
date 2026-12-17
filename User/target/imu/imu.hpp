#pragma once

#include <cstdint>

#include "VQFModule.hpp"
#include "spsc_queue.hpp"
#include "topic.hpp"

namespace imu {

struct EulerAngles_t {
    float Roll_Angle = 0.0f;
    float Pitch_Angle = 0.0f;
    float Yaw_Angle = 0.0f;
    float Roll_Speed = 0.0f;
    float Pitch_Speed = 0.0f;
    float Yaw_Speed = 0.0f;
};

class IMU_C {
public:
    explicit IMU_C(const char* topic_name = "vqf_output");

    // Drain queued VQF messages and keep the newest valid output.
    bool Update(uint32_t now_ms);

    const VqfOutput<float>& GetOutput() const {return latest_;}
    const EulerAngles_t& GetEulerAngles() const {return EulerAngles_;}
private:
    static bool IsValid(const VqfOutput<float>& output);

    LibXR::SPSCQueue<VqfOutput<float>> queue_{16};
    LibXR::Topic::QueuedSubscriber subscriber_;
    VqfOutput<float> latest_{};
    EulerAngles_t EulerAngles_{};
    uint32_t last_update_ms_ = 0;
    bool has_output_ = false;
};

}  // namespace imu

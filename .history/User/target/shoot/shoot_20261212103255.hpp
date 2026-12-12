#pragma once
#include <cstdint>
#include <memory>

#include "fric.hpp"
#include "ramm.hpp"
#include "remote.hpp"

namespace shoot {

// 发射机构总装：摩擦轮起转时序 + 拨弹门控 + 跨机构故障联动。
// 不含任何闭环控制，1 kHz 调用。
class Shoot {
public:
    // 发射模式，遥控映射由单参数 Shoot_Loop 完成。
    enum class FricMode : uint8_t {OFF,Ramp,ON,Fault};  //关摩擦轮，摩擦轮斜坡，摩擦轮达速，故障
    enum class RammMode : uint8_t {Ready,ON,Stuck,Fault}   //预位，运行，卡弹（反转），故障

    struct Input {
        FireMode mode = FireMode::Safe;
        bool rc_online = false;        // 遥控在线；掉线一律按 Safe 处理
        bool reset = false;            // 复位故障（边沿由调用方保证）
        bool emergency_stop = false;
    };

    struct Config_t {
        fric::Fric_C::Config_t fric_config;
        ramm::Ramm_C::Config_t ramm_config;

        float Fire_Speed_ = 500.0f;          // 摩擦轮工作转速（输出轴 rad/s）
        float Ready_Ratio_ = 0.95f;         // 实际转速达到目标的该比例才算起转完成
        uint16_t Ready_Hold_MS_ = 30;       // 判据需保持的时间
        uint16_t Spinup_Timeout_MS_ = 800;  // 起转超时 -> Fault
        uint16_t Cooldown_MS_ = 1500;       // 收扳机后继续空转的时间
        uint8_t Burst_Shots_ = 0;           // >0 时窗口内最多发数，0 为不限
        uint16_t Burst_Window_MS_ = 3000;
    };

    enum class State : uint8_t { Disabled, Spinup, Ready, Cooldown, Fault };

    Shoot();
    explicit Shoot(const Config_t& config);

    bool Shoot_Init(uint32_t now_ms);
    void Shoot_Loop(uint32_t now_ms, const Input& input);

    void EmergencyStop();
    void ClearFault(uint32_t now_ms);

    bool IsReady() const;
    State GetState() const { return state_; }
    const fric::Fric_C& GetFric() const { return Fric_; }
    const ramm::Ramm_C& GetRammer() const { return Ramm_; }

private:
    bool Ready_To_Fire() const;
    bool Burst_Allows(uint32_t now_ms);
    void Enter(State next, uint32_t now_ms);
    void GetTargets(uint32_t now_ms);

    Config_t config_;
    fric::Fric_C Fric_;
    ramm::Ramm_C Ramm_;
    std::unique_ptr<remote::Remote_C<Module::Remote::DT7::Remote>> Remote_;

    State state_ = State::Disabled;
    uint32_t state_start_ms_ = 0;
    uint32_t ready_start_ms_ = 0;
    bool ready_timing_ = false;
    uint32_t cooldown_start_ms_ = 0;

    uint32_t last_shot_count_ = 0;
    uint32_t burst_window_start_ms_ = 0;
    uint8_t burst_count_ = 0;

    bool single_pending_ = false;
    FireMode last_mode_ = FireMode::Safe;
    bool initialized_ = false;
};

}  // namespace shoot

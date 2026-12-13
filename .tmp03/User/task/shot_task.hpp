#pragma once

#include <atomic>
#include <cstdint>

#include "DJIMotor.hpp"
#include "driver/adrc.hpp"
#include "driver/rc.hpp"
#include "libxr.hpp"
#include "driver/vision_protocol.hpp"

namespace task
{
struct TaskDef;

// 双摩擦轮与拨弹状态机；内部控制状态由 shot 线程修改，状态量供其他线程观测。
class Shot
{
 public:
  void Init(); // 创建遥控、电机反馈订阅和命令 Topic。
  void Update(float dt, bool motion_go); // 周期更新；motion_go 为云台线程发布的总放行。
  void UpdateObservation(uint32_t now_ms); // 发射线程内更新只读观测快照。

  uint32_t Shots() const { return shots_.load(std::memory_order_relaxed); }
  uint8_t VisionAcknowledged() const { return vision_session_.Acknowledged(); }

 private:
  struct Motor
  {
    LibXR::SPSCQueue<DJIMotor::SolvedFeedback>* queue = nullptr;
    LibXR::Topic::QueuedSubscriber* subscriber = nullptr;
    LibXR::Topic command{};
    DJIMotor::SolvedFeedback feedback{};
    LibXR::MillisecondTimestamp last_rx{};
    bool seen = false;
    bool online = false;
    float filtered_rpm = 0.0f;
    float raw_rpm = 0.0f;          // 未滤波反馈转速，ADRC 直接使用。
    float previous_rpm = 0.0f;
    float filtered_delta_rpm = 0.0f;
    float last_raw = 0.0f;         // 上一拍原始电流计数，供 ADRC 切换时播种。
    drv::AdrcSpeed adrc{};         // 专门的摩擦轮 ADRC 驱动。
  };

  enum class FeedState : uint8_t { IDLE, ADVANCE, REVERSE };

  static void InitMotor(Motor& motor, const char* feedback_topic,
                        const char* command_topic);
  void UpdateMotor(Motor& motor, LibXR::MillisecondTimestamp now);
  float FrictionRaw(Motor& motor, float target_rpm, float speed_rpm, float dt);
  static void Publish(Motor& motor, float torque_nm);
  void PublishFriction(Motor& motor, float raw_current);
  void ResetFeed(float position_deg);
  float FeedControl(float dt, float position_deg, float speed_rpm);

  drv::Rc rc_{};
  Motor left_{};
  Motor right_{};
  Motor feeder_{};
  float friction_target_rpm_ = 0.0f;
  bool adrc_active_ = false;    // 本周期摩擦轮是否走 ADRC。
  bool adrc_available_ = false; // 参数校验通过才允许切换。
  FeedState feed_state_ = FeedState::IDLE;
  float target_deg_ = 0.0f;
  float last_target_deg_ = 0.0f;
  float error_integral_ = 0.0f;
  uint16_t ready_ticks_ = 0;
  uint16_t feed_ticks_ = 0;
  uint16_t pause_ticks_ = 0;
  uint16_t stall_ticks_ = 0;
  uint16_t reverse_ticks_ = 0;
  uint8_t consecutive_jams_ = 0;
  bool jam_locked_ = false;
  bool feed_seeded_ = false;
  int et_fire_mode_ = 0;
  bool et_trigger_released_ = false;
  bool et_trigger_previous_ = false;
  bool et_trigger_pressed_ = false;
  vision::ShotSession vision_session_;
  uint32_t vision_generation_ = 0, vision_feed_started_ms_ = 0;
  bool vision_feed_ = false;
  std::atomic<bool> vision_fault_{false};

  std::atomic<bool> ready_{false};
  std::atomic<bool> spinning_{false};
  std::atomic<bool> stalled_{false};
  std::atomic<uint32_t> shots_{0};
  std::atomic<float> left_rpm_{0.0f};
  std::atomic<float> right_rpm_{0.0f};
  std::atomic<float> feed_error_deg_{0.0f};
  /* 在线标志：第一位为左摩擦轮，第二位为右摩擦轮，第三位为拨弹轮。 */
  std::atomic<uint32_t> motor_online_mask_{0};
};

Shot& GetShot(); // 获取发射状态机实例。
void BindShotGate(std::atomic<bool>& gate); // 绑定共享放行状态，不直接启动电机。
void ShotTask(const TaskDef& self); // 发射线程入口，周期与栈见 shot_config.hpp。
}  // task 命名空间结束。

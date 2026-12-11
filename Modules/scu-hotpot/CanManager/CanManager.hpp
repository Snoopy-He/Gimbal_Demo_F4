#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 周期聚合并发送不同模块提供的经典 CAN 与 CAN FD 控制帧
depends: []
=== END MANIFEST === */
// clang-format on

/*
notes:
  - start_thread 为 false 时需手动调用 Start() 注册接收回调并启动周期任务
  - 外部自行调度发送时改用 RegisterCallbacks() + SendOnce()，不要调用 Start()
  - 使用 CANBus::Classic/FD 显式绑定控制器，alias 仅用于诊断查询
  - 每个设备的 timeout_ms 必须 >= period_ms * 2，否则构造期 REQUIRE 失败
  - 同一帧组内设备的存活性相互耦合：任一成员超时则整帧不发
  - 追加设备到已有帧组是安全相关决策，需考虑超时对其他成员的影响
*/

#include <algorithm>
#include <cstring>
#include <vector>

#include "CanBusDevice.hpp"
#include "libxr.hpp"
#include "can.hpp"
#include "lockfree_list.hpp"

namespace Module::CanManager
{

/// 总线配置：构造期探测并固化 / Bus configuration, probed and frozen at construction
///
/// @note 刻意不保存构造参数里的设备列表。那是一个 `std::initializer_list`，其后备
///       数组的生命周期只到构造调用所在的完整表达式结束，长期保存必然悬垂。设备在
///       构造期就被复制进 CANBusNode 的链表。
///       Deliberately does not keep the caller's device list: that is an
///       `std::initializer_list` whose backing array dies at the end of the
///       full-expression containing the constructor call.
struct BusConfig
{
  const char* alias = nullptr;                     ///< 诊断名称 / Diagnostic name
  LibXR::CAN* can_controller = nullptr;            ///< 外设指针 / Peripheral pointer
  FrameKind kind = FrameKind::CLASSIC;             ///< 帧格式 / Frame format
  std::size_t max_payload_length = MAX_CLASSIC_PAYLOAD;  ///< 最大载荷 / Max payload
};

/// 用户侧总线声明 / User-facing bus declaration
struct CANBus
{
  const char* alias;                        ///< 诊断名称 / Diagnostic name
  FrameKind frame_kind;                     ///< 该总线的帧格式 / Frame format
  // XRobot can store this declaration before constructing the manager.
  // Own the pointers; a factory's initializer_list backing array is temporary.
  std::vector<CanBusDevice*> devices;
  LibXR::CAN* can_controller = nullptr;
  LibXR::FDCAN* fdcan_controller = nullptr;

  static CANBus Classic(LibXR::CAN& controller,
                        std::initializer_list<CanBusDevice*> devices,
                        const char* name = "can")
  {
    return {name, FrameKind::CLASSIC, devices, &controller, nullptr};
  }

  static CANBus FD(LibXR::FDCAN& controller,
                   std::initializer_list<CanBusDevice*> devices,
                   const char* name = "fdcan")
  {
    return {name, FrameKind::FD, devices, &controller, &controller};
  }
};

/// 帧组键：唯一标识一个帧组 / Frame group key
struct FrameGroupKey
{
  uint32_t id;            ///< 帧标识 / Frame ID
  LibXR::CAN::Type type;  ///< 帧类型 / Frame type

  bool operator==(const FrameGroupKey& other) const = default;
};

/// 帧组：共享同一帧的设备集合 / Frame group: devices sharing one frame
///
/// @note 不持有帧缓冲。每个周期在栈上从零重建载荷：未被任何设备占用的字节保持为 0，
///       且任一成员不可用时整份载荷直接作废，不会有半新半旧的字节留到下一周期。
///       Holds no frame buffer; the payload is rebuilt from zero on the stack each
///       cycle and discarded wholesale if any member is unavailable.
struct FrameGroup
{
  FrameGroupKey key;             ///< 帧组键 / Frame group key
  LibXR::LockFreeList* devices;  ///< 该帧组中的设备 / Devices in this group
  uint64_t claimed_mask;         ///< 已占用字节掩码 / Claimed byte mask
  std::size_t min_frame_length;  ///< 成员声明的最小帧长上界 / Max of members' minimums
};

/// 一条总线的运行时状态 / Runtime state for one bus
struct CANBusNode
{
  BusConfig config;                              ///< 固化的配置 / Frozen config
  LibXR::LockFreeList* can_devices = nullptr;    ///< 该总线上的设备 / Devices
  LibXR::LockFreeList* frame_groups = nullptr;   ///< 帧组列表 / Frame groups

  std::atomic<bool> is_bus_off{false};     ///< 是否处于 bus-off / Bus-off latch
  std::atomic<uint32_t> bus_off_count{0};  ///< bus-off 进入次数 / Bus-off entries

  /// 仅由 OnMonitor() 读写，用于"仅在变化时打印"
  /// Touched only by OnMonitor(), for print-on-change
  uint32_t reported_bus_off_count = 0;
  bool reported_is_bus_off = false;

  CANBusNode() = default;
};

}  // namespace Module::CanManager

namespace Module::CanManager::detail
{

/// 低 @p length 位置 1，避开 uint64_t 移位 64 位的 UB
/// Low @p length bits set, avoiding the UB of shifting a uint64_t by 64
constexpr uint64_t LowBitMask(std::size_t length)
{
  return length >= 64u ? ~uint64_t{0} : ((uint64_t{1} << length) - 1u);
}

/// 该帧类型能否在这条总线上收发 / Whether the type is usable on this bus
///
/// - `ERROR` 由 CanManager 自己占用，`TYPE_NUM` 只是计数上界，都不是可用类型。
/// - FD 总线只有 STANDARD / EXTENDED 两档订阅链（`FDCAN::subscriber_list_fd_` 的长度
///   就是 `Type::REMOTE_STANDARD`），而且 CAN FD 协议本身没有远程帧。
constexpr bool FrameTypeIsUsable(LibXR::CAN::Type type, FrameKind kind)
{
  switch (type)
  {
    case LibXR::CAN::Type::STANDARD:
    case LibXR::CAN::Type::EXTENDED:
      return true;
    case LibXR::CAN::Type::REMOTE_STANDARD:
    case LibXR::CAN::Type::REMOTE_EXTENDED:
      return kind == FrameKind::CLASSIC;
    default:
      return false;
  }
}

/// 帧标识是否落在该类型的合法范围内 / Whether the ID fits the type's range
constexpr bool FrameIdIsInRange(uint32_t id, LibXR::CAN::Type type)
{
  switch (type)
  {
    case LibXR::CAN::Type::STANDARD:
    case LibXR::CAN::Type::REMOTE_STANDARD:
      return id <= 0x7FFu;
    case LibXR::CAN::Type::EXTENDED:
    case LibXR::CAN::Type::REMOTE_EXTENDED:
      return id <= 0x1FFFFFFFu;
    default:
      return false;
  }
}

/// 向上取整到 CAN FD 的合法长度档位 / Round up to a legal CAN FD length
/// 合法档位：0-8, 12, 16, 20, 24, 32, 48, 64
constexpr std::size_t RoundUpToFdLength(std::size_t length)
{
  constexpr std::size_t STEPS[] = {12u, 16u, 20u, 24u, 32u, 48u, MAX_FD_PAYLOAD};

  if (length <= MAX_CLASSIC_PAYLOAD)
  {
    return length;
  }
  for (std::size_t step : STEPS)
  {
    if (length <= step)
    {
      return step;
    }
  }
  return MAX_FD_PAYLOAD;
}

}  // namespace Module::CanManager::detail

/// 周期聚合并发送多个设备的 CAN / CAN FD 控制帧
/// Periodically aggregates and transmits CAN / CAN FD control frames from devices
///
/// @note 生命周期约定：拓扑在构造期冻结，构造期分配的链表与节点刻意不回收，析构不做
///       释放——本模块按 XRobot 约定与程序同生命周期，加回收逻辑只会引入本不存在的
///       并发销毁路径。
///       Lifetime contract: the topology is frozen at construction and the lists and
///       nodes allocated there are intentionally never freed.
class CanManager
{
 public:
  using CANBus = Module::CanManager::CANBus;
  using CanBusDevice = Module::CanManager::CanBusDevice;
  using FrameKind = Module::CanManager::FrameKind;
  using TxSpec = Module::CanManager::TxSpec;
  using FilterConfig = Module::CanManager::FilterConfig;
  using BusConfig = Module::CanManager::BusConfig;
  using CANBusNode = Module::CanManager::CANBusNode;
  using FrameGroup = Module::CanManager::FrameGroup;
  using FrameGroupKey = Module::CanManager::FrameGroupKey;
  using SnapshotResult = Module::CanManager::CommandSlot::SnapshotResult;

  /// @param can_buses        总线与设备拓扑，构造后冻结 / Topology, frozen afterwards
  /// @param period_ms        发送周期 / Transmit period
  /// @param task_stack_depth 周期任务栈深度 / Periodic task stack depth
  /// @param task_priority    周期任务优先级 / Periodic task priority
  /// @param start_thread     是否在构造末尾调用 Start() / Whether to Start() here
  CanManager(std::initializer_list<CANBus> can_buses, uint32_t period_ms = 10,
             size_t task_stack_depth = 1024,
             LibXR::Thread::Priority task_priority = LibXR::Thread::Priority::HIGH,
             bool start_thread = false)
      : period_ms_(period_ms),
        task_stack_depth_(task_stack_depth),
        task_priority_(task_priority)
  {
    REQUIRE(period_ms_ > 0u);
    REQUIRE(can_buses.size() > 0u);

    for (const auto& user_bus : can_buses)
    {
      REQUIRE(user_bus.alias != nullptr);
      auto* can_controller = user_bus.can_controller;
      const bool is_fdcan = user_bus.fdcan_controller != nullptr;
      REQUIRE(can_controller != nullptr);
      REQUIRE(!is_fdcan || can_controller == user_bus.fdcan_controller);

      // FD 模式要求硬件本身就是 FDCAN；CLASSIC 模式在 CAN 与 FDCAN 上都能跑
      REQUIRE(user_bus.frame_kind == FrameKind::CLASSIC || is_fdcan);
      REQUIRE(user_bus.devices.size() > 0u);

      BusConfig bus_config;
      bus_config.alias = user_bus.alias;
      bus_config.can_controller = can_controller;
      bus_config.kind = user_bus.frame_kind;
      bus_config.max_payload_length = Module::CanManager::MaxPayloadOf(user_bus.frame_kind);

      // 就地构造，避免拷贝含 atomic 成员的 CANBusNode
      auto* node = new (std::align_val_t(LibXR::CONCURRENCY_ALIGNMENT))
          LibXR::LockFreeList::Node<CANBusNode>();
      node->data_.config = bus_config;
      node->data_.can_devices = new LibXR::LockFreeList();
      node->data_.frame_groups = new LibXR::LockFreeList();

      for (auto* device : user_bus.devices)
      {
        ValidateDevice(device, bus_config, period_ms_);
        // 同一设备被挂到两条总线（或同一总线两次）会导致重复的接收注册
        REQUIRE(!IsAlreadyRegistered(device, node->data_));
        AddDeviceToBus(device, node->data_);
      }

      can_list_.Add(*node);
    }

    if (start_thread)
    {
      Start();
    }
  }

  /// 注册收发回调并启动周期发送任务。重复调用是安全的空操作。
  /// Register callbacks and start the periodic task. Idempotent.
  void Start()
  {
    RegisterCallbacks();
    StartThread();
  }

  /// 只注册接收与错误回调，不启动线程。
  /// Register receive and error callbacks only, without starting the thread.
  ///
  /// 外部自行调度 SendOnce()（含宿主测试）时用这个。重复调用是安全的空操作——否则会
  /// 重复注册全部过滤器，每帧回调跑多遍。
  void RegisterCallbacks()
  {
    if (callbacks_registered_)
    {
      return;
    }
    callbacks_registered_ = true;

    can_list_.Foreach<CANBusNode>(
        [](CANBusNode& bus)
        {
          // 错误帧一律走经典订阅链，与总线 kind 无关：所有驱动都把错误事件封成
          // ClassicPack 交给 CAN::OnMessage 分发（见 driver/st/stm32_canfd.cpp），
          // FD 订阅链既收不到 ERROR，数组长度也只到 STANDARD / EXTENDED 两档，
          // 用 Type::ERROR 走 FDCAN::Register 会越界写。
          bus.config.can_controller->Register(
              LibXR::CAN::Callback::Create(&ErrorTrampoline, &bus),
              LibXR::CAN::Type::ERROR);

          bus.can_devices->Foreach<CanBusDevice*>(
              [&bus](CanBusDevice* const& device)
              {
                const auto filter = device->GetRxFilter();
                if (!filter.has_value())
                {
                  return LibXR::ErrorCode::OK;  // 未声明过滤器的设备不接收
                }

                if (bus.config.kind == FrameKind::FD)
                {
                  auto* fdcan = static_cast<LibXR::FDCAN*>(bus.config.can_controller);
                  fdcan->Register(LibXR::FDCAN::CallbackFD::Create(&FdTrampoline, device),
                                  filter->type, filter->mode, filter->start_id_mask,
                                  filter->end_id_mask);
                }
                else
                {
                  bus.config.can_controller->Register(
                      LibXR::CAN::Callback::Create(&ClassicTrampoline, device),
                      filter->type, filter->mode, filter->start_id_mask,
                      filter->end_id_mask);
                }

                return LibXR::ErrorCode::OK;
              });

          return LibXR::ErrorCode::OK;
        });
  }

  /// 启动周期发送任务。重复调用是安全的空操作。
  /// Start the periodic transmit task. Idempotent.
  void StartThread()
  {
    if (thread_started_)
    {
      return;
    }
    thread_started_ = true;
    thread_.Create(this, ThreadEntry, "can_manager", task_stack_depth_, task_priority_);
  }

  /// 执行一个发送周期：遍历所有总线与帧组，组帧并提交。
  /// Run one transmit cycle over every bus and frame group.
  ///
  /// 由周期任务调用；外部自行调度时也可以直接调用。
  void SendOnce()
  {
    can_list_.Foreach<CANBusNode>(
        [this](CANBusNode& bus)
        {
          // bus-off 期间停发该总线的全部帧，其他总线不受影响
          if (EvaluateBusOff(bus))
          {
            return LibXR::ErrorCode::OK;
          }

          bus.frame_groups->Foreach<FrameGroup>(
              [this, &bus](FrameGroup& group)
              {
                SendGroup(bus, group);
                return LibXR::ErrorCode::OK;
              });

          return LibXR::ErrorCode::OK;
        });
  }

  /// 上报诊断计数。仅在数值变化时打印，避免每个监控周期刷屏。
  /// Report diagnostics, printing only on change.
  void OnMonitor()
  {
    const uint32_t send_errors = send_error_count_.load(std::memory_order_relaxed);
    if (send_errors != reported_send_error_count_)
    {
      reported_send_error_count_ = send_errors;
      LibXR::STDIO::Printf<"CanManager: send_error_count=%u\n">(send_errors);
    }

    can_list_.Foreach<CANBusNode>(
        [](CANBusNode& bus)
        {
          const bool is_off = bus.is_bus_off.load(std::memory_order_relaxed);
          const uint32_t off_count = bus.bus_off_count.load(std::memory_order_relaxed);

          if (off_count != bus.reported_bus_off_count ||
              is_off != bus.reported_is_bus_off)
          {
            bus.reported_bus_off_count = off_count;
            bus.reported_is_bus_off = is_off;
            LibXR::STDIO::Printf<
                "CanManager: bus=%s bus_off_count=%u current_state=%s\n">(
                bus.config.alias, off_count, is_off ? "OFF" : "ACTIVE");
          }

          return LibXR::ErrorCode::OK;
        });
  }

  /// 发送失败累计次数（AddMessage 返回 FULL）/ Cumulative AddMessage FULL results
  uint32_t GetSendErrorCount() const
  {
    return send_error_count_.load(std::memory_order_relaxed);
  }

  /// 指定总线的 bus-off 进入次数；别名不存在时返回 0
  /// Bus-off entry count for one bus; 0 if the alias is unknown
  uint32_t GetBusOffCount(const char* alias)
  {
    REQUIRE(alias != nullptr);

    uint32_t count = 0;
    can_list_.Foreach<CANBusNode>(
        [alias, &count](CANBusNode& bus)
        {
          if (std::strcmp(bus.config.alias, alias) == 0)
          {
            count = bus.bus_off_count.load(std::memory_order_relaxed);
            return LibXR::ErrorCode::FAILED;  // 命中即提前退出
          }
          return LibXR::ErrorCode::OK;
        });
    return count;
  }

  /// 指定总线当前是否被判为 bus-off；别名不存在时返回 false
  /// Whether one bus is currently considered bus-off; false if the alias is unknown
  bool IsBusOff(const char* alias)
  {
    REQUIRE(alias != nullptr);

    bool is_off = false;
    can_list_.Foreach<CANBusNode>(
        [alias, &is_off](CANBusNode& bus)
        {
          if (std::strcmp(bus.config.alias, alias) == 0)
          {
            is_off = bus.is_bus_off.load(std::memory_order_relaxed);
            return LibXR::ErrorCode::FAILED;
          }
          return LibXR::ErrorCode::OK;
        });
    return is_off;
  }

 private:
  // ---- 构造期校验与拓扑构建 / Construction-time validation and topology build ----

  /// 校验一个设备的发送声明与接收过滤器 / Validate one device's tx spec and rx filter
  static void ValidateDevice(const CanBusDevice* device, const BusConfig& bus_config,
                             uint32_t period_ms)
  {
    REQUIRE(device != nullptr);

    const auto& tx = device->GetTxSpec();

    REQUIRE(tx.length > 0u);
    REQUIRE(tx.offset + tx.length <= bus_config.max_payload_length);
    // 撑不到总线容量之外；0 表示不声明最小帧长
    REQUIRE(tx.min_frame_length <= bus_config.max_payload_length);
    REQUIRE(Module::CanManager::detail::FrameTypeIsUsable(tx.type, bus_config.kind));
    REQUIRE(Module::CanManager::detail::FrameIdIsInRange(tx.id, tx.type));

    // 至少两个周期：低于此值时一次正常的调度抖动就会把整帧判为过期
    REQUIRE(static_cast<uint64_t>(tx.timeout_ms) >=
            static_cast<uint64_t>(period_ms) * 2u);

    // 接收过滤器同样受总线帧格式约束：FD 订阅链只认 STANDARD / EXTENDED，
    // 而 ERROR 那一档由 CanManager 自己占用
    const auto filter = device->GetRxFilter();
    if (filter.has_value())
    {
      REQUIRE(
          Module::CanManager::detail::FrameTypeIsUsable(filter->type, bus_config.kind));
    }
  }

  /// 该设备是否已经挂在任何一条总线上 / Whether the device is already on some bus
  bool IsAlreadyRegistered(const CanBusDevice* device, CANBusNode& current_bus)
  {
    bool found = false;

    auto scan = [device, &found](LibXR::LockFreeList& devices)
    {
      devices.Foreach<CanBusDevice*>(
          [device, &found](CanBusDevice* const& candidate)
          {
            if (candidate == device)
            {
              found = true;
              return LibXR::ErrorCode::FAILED;
            }
            return LibXR::ErrorCode::OK;
          });
    };

    // 正在构建的这条总线还没进 can_list_，单独扫一遍
    scan(*current_bus.can_devices);

    can_list_.Foreach<CANBusNode>(
        [&scan, &found](CANBusNode& bus)
        {
          scan(*bus.can_devices);
          return found ? LibXR::ErrorCode::FAILED : LibXR::ErrorCode::OK;
        });

    return found;
  }

  static LibXR::LockFreeList::BaseNode* MakeDeviceNode(CanBusDevice* device)
  {
    return new (std::align_val_t(LibXR::CONCURRENCY_ALIGNMENT))
        LibXR::LockFreeList::Node<CanBusDevice*>(device);
  }

  /// 把设备挂进所属帧组与总线设备列表 / Attach the device to its frame group and bus
  static void AddDeviceToBus(CanBusDevice* device, CANBusNode& bus)
  {
    const auto& tx = device->GetTxSpec();
    const FrameGroupKey key{tx.id, tx.type};

    FrameGroup* group = nullptr;
    bus.frame_groups->Foreach<FrameGroup>(
        [key, &group](FrameGroup& candidate)
        {
          if (candidate.key == key)
          {
            group = &candidate;
            return LibXR::ErrorCode::FAILED;  // 命中即提前退出
          }
          return LibXR::ErrorCode::OK;
        });

    if (group == nullptr)
    {
      FrameGroup fresh{};
      fresh.key = key;
      fresh.devices = new LibXR::LockFreeList();
      fresh.claimed_mask = 0u;
      fresh.min_frame_length = 0u;

      auto* group_node = new (std::align_val_t(LibXR::CONCURRENCY_ALIGNMENT))
          LibXR::LockFreeList::Node<FrameGroup>(fresh);
      bus.frame_groups->Add(*group_node);
      group = &group_node->data_;
    }

    // 同一帧组内两个设备不得占用重叠的字节区间
    const uint64_t device_mask = Module::CanManager::detail::LowBitMask(tx.length)
                                 << tx.offset;
    REQUIRE((group->claimed_mask & device_mask) == 0u);
    group->claimed_mask |= device_mask;

    // 定长帧协议里每个成员都会声明同一个值，取最大者即可；成员之间不必一致
    group->min_frame_length = std::max(group->min_frame_length, tx.min_frame_length);

    group->devices->Add(*MakeDeviceNode(device));
    bus.can_devices->Add(*MakeDeviceNode(device));
  }

  // ---- 发送路径 / Transmit path ----

  /// 组一帧并提交。任一成员不可用则整帧不发。
  /// Build one frame and submit it; nothing is sent unless every member is available.
  ///
  /// 单趟读取：每个成员的快照直接落到栈上的载荷缓冲，任一成员失败就整份丢弃。不做
  /// "先判定可用性、再读一遍"的两趟处理——第二趟可能撞上并发写入返回 TORN，而
  /// ASSERT 在 release 下被编译掉，残缺字节会照样发上总线。
  void SendGroup(CANBusNode& bus, FrameGroup& group)
  {
    // 每周期从零重建：未被任何设备占用的字节恒为 0，不会残留上一周期的数据
    std::byte payload[Module::CanManager::MAX_FD_PAYLOAD] = {};
    std::size_t max_end = 0u;
    bool all_available = true;

    group.devices->Foreach<CanBusDevice*>(
        [&payload, &max_end, &all_available](CanBusDevice* const& device)
        {
          const auto& tx = device->GetTxSpec();

          LibXR::MillisecondTimestamp published_at;
          const auto result =
              device->ReadCommandSnapshot(payload + tx.offset, published_at);

          // now 在读之后采样，保证 published_at <= now。反过来（先采 now 再读）会让刚
          // 写进来的命令出现 published_at > now，而 MillisecondTimestamp 的减法把这
          // 当作一次回绕，返回一个巨大的年龄，把最新鲜的数据判成超时。
          const auto now = LibXR::Timebase::GetMilliseconds();

          if (result != SnapshotResult::OK ||
              static_cast<uint32_t>(now - published_at) > tx.timeout_ms)
          {
            all_available = false;
            return LibXR::ErrorCode::FAILED;  // 提前退出，载荷整份作废
          }

          max_end = std::max(max_end, tx.offset + tx.length);
          return LibXR::ErrorCode::OK;
        });

    if (!all_available)
    {
      return;
    }

    // 定长帧协议（DJI 电调、达妙一拖四）要求整帧 8 字节，只按"最高被占用的字节"推出
    // 帧长会发出短帧；补出的字节已在栈上零初始化过
    const std::size_t declared = std::max(max_end, group.min_frame_length);

    const std::size_t length = bus.config.kind == FrameKind::FD
                                   ? Module::CanManager::detail::RoundUpToFdLength(declared)
                                   : declared;

    if (Submit(bus, group.key, payload, length) == LibXR::ErrorCode::FULL)
    {
      send_error_count_.fetch_add(1u, std::memory_order_relaxed);
    }
  }

  /// 按总线帧格式打包并交给驱动 / Pack per the bus frame format and hand to the driver
  static LibXR::ErrorCode Submit(CANBusNode& bus, const FrameGroupKey& key,
                                 const std::byte* payload, std::size_t length)
  {
    if (bus.config.kind == FrameKind::FD)
    {
      LibXR::FDCAN::FDPack pack{};
      pack.id = key.id;
      pack.type = key.type;
      pack.len = static_cast<uint8_t>(length);
      std::memcpy(pack.data, payload, length);

      auto* fdcan = static_cast<LibXR::FDCAN*>(bus.config.can_controller);
      return fdcan->AddMessage(pack);
    }

    LibXR::CAN::ClassicPack pack{};
    pack.id = key.id;
    pack.type = key.type;
    pack.dlc = static_cast<uint8_t>(length);
    std::memcpy(pack.data, payload, length);

    return bus.config.can_controller->AddMessage(pack);
  }

  // ---- bus-off 判定与恢复 / Bus-off detection and recovery ----

  /// 该总线当前是否处于 bus-off，顺带更新计数
  /// Whether the bus is currently bus-off, updating the counters on the way
  ///
  /// GetErrorState() 是权威来源（stm32_can / stm32_canfd / ch32_can 都实现了），
  /// 恢复也靠它：控制器自动重新入网后这里立刻返回 false，发送随即恢复。ERROR 帧回调只
  /// 负责在中断里低延迟打标记，并作为不实现 GetErrorState() 的驱动的唯一依据。
  static bool EvaluateBusOff(CANBusNode& bus)
  {
    LibXR::CAN::ErrorState state{};
    if (bus.config.can_controller->GetErrorState(state) == LibXR::ErrorCode::OK)
    {
      CountBusOffEdge(bus, state.bus_off);
      return state.bus_off;
    }

    return bus.is_bus_off.load(std::memory_order_relaxed);
  }

  /// 更新 bus-off 标记，仅在 false -> true 的边沿累加计数
  /// Update the latch, counting only false -> true edges
  static void CountBusOffEdge(CANBusNode& bus, bool is_off)
  {
    const bool was_off = bus.is_bus_off.exchange(is_off, std::memory_order_relaxed);
    if (!was_off && is_off)
    {
      bus.bus_off_count.fetch_add(1u, std::memory_order_relaxed);
    }
  }

  // ---- 回调跳板 / Callback trampolines ----

  static void ClassicTrampoline(bool in_isr, CanBusDevice* device,
                                const LibXR::CAN::ClassicPack& pack)
  {
    UNUSED(in_isr);
    device->OnRxFrame(pack.id, pack.type, reinterpret_cast<const std::byte*>(pack.data),
                      pack.dlc);
  }

  static void FdTrampoline(bool in_isr, CanBusDevice* device,
                           const LibXR::FDCAN::FDPack& pack)
  {
    UNUSED(in_isr);
    device->OnRxFrame(pack.id, pack.type, reinterpret_cast<const std::byte*>(pack.data),
                      pack.len);
  }

  /// 错误帧回调，经典与 FD 总线共用 / Error-frame callback, shared by both bus kinds
  static void ErrorTrampoline(bool in_isr, CANBusNode* bus,
                              const LibXR::CAN::ClassicPack& pack)
  {
    UNUSED(in_isr);

    if (!LibXR::CAN::IsErrorId(pack.id))
    {
      return;
    }

    const bool is_bus_off =
        pack.id == LibXR::CAN::FromErrorID(LibXR::CAN::ErrorID::CAN_ERROR_ID_BUS_OFF);

    // 驱动的错误分类是互斥的：报出别的错误码就说明控制器已不在 bus-off。没有
    // BUS_ACTIVE 这类"恢复"错误码，这是 GetErrorState() 不可用时唯一的恢复路径。
    CountBusOffEdge(*bus, is_bus_off);
  }

  static void ThreadEntry(CanManager* manager)
  {
    auto last_wakeup = LibXR::Timebase::GetMilliseconds();
    while (true)
    {
      manager->SendOnce();
      LibXR::Thread::SleepUntil(last_wakeup, manager->period_ms_);
    }
  }

  LibXR::LockFreeList can_list_;  ///< 总线列表 / Bus list

  uint32_t period_ms_;
  size_t task_stack_depth_;
  LibXR::Thread::Priority task_priority_;
  LibXR::Thread thread_;

  bool callbacks_registered_ = false;
  bool thread_started_ = false;

  std::atomic<uint32_t> send_error_count_{0};
  uint32_t reported_send_error_count_ = 0;  ///< 仅由 OnMonitor() 读写
};

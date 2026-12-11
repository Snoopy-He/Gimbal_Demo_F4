# CanManager

周期聚合并发送不同模块提供的经典 CAN 与 CAN FD 控制帧

## 概述

CanManager 负责将多个设备（模块）的控制命令聚合到共享的 CAN 帧中，并按固定周期发送到总线上。每个设备通过 `CanBusDevice` 接口提供其发送规格（帧 ID、偏移量、长度、超时等）和接收过滤器配置。

### 核心特性

- **帧组共享**：多个设备可以共享同一 CAN 帧（相同 ID 和类型），按各自的偏移量写入不同的字节区域
- **超时门控**：帧组内任一成员超时，整帧不发送，避免发送部分过期的控制数据
- **多总线支持**：可同时管理多条 CAN/FDCAN 总线，每条总线独立配置为经典模式或 FD 模式
- **Bus-off 处理**：以控制器错误状态为准跟踪 bus-off，期间只停发该条总线，其他总线不受影响
- **接收路由**：按设备声明的过滤器将接收到的帧路由到对应设备的 `OnRxFrame()` 回调

## Required Hardware

- `can` 或 `fdcan`：至少一条 CAN/FDCAN 总线

## Constructor Arguments

```cpp
CanManager(
  std::initializer_list<CANBus> can_buses,
  uint32_t period_ms = 10,
  size_t task_stack_depth = 1024,
  LibXR::Thread::Priority task_priority = LibXR::Thread::Priority::HIGH,
  bool start_thread = false
)
```

### 参数说明

- **can_buses**: 总线配置列表，每条总线包含：
  - `CANBus::Classic(CAN&, devices, name)` / `CANBus::FD(FDCAN&, devices, name)` 显式绑定控制器
  - `alias`: 仅用于日志和查询的诊断名称，不进行硬件查找
  - `frame_kind`: 帧类型（`FrameKind::CLASSIC` 或 `FrameKind::FD`）
  - `devices`: 该总线上的设备列表
- **period_ms**: 发送周期（毫秒）
- **task_stack_depth**: 周期任务的栈深度
- **task_priority**: 周期任务的优先级
- **start_thread**: 是否在构造时启动线程（推荐为 `false`，构造完成后手动调用 `Start()`）

### 构造期校验

以下条件在构造时用 `REQUIRE` 检查，不满足即触发致命错误——都是配置错误，不是运行期状态：

- `period_ms > 0`，总线列表与每条总线的设备列表非空，诊断名称和控制器指针非空
- `FrameKind::FD` 的总线必须绑定到真正的 `FDCAN` 外设
- 每个设备 `length > 0` 且 `offset + length <= 8`（经典）或 `<= 64`（FD）
- `min_frame_length` 不超过该总线的载荷上限（8 或 64）
- 发送帧类型可用：FD 总线不接受远程帧，任何总线都不接受 `Type::ERROR`
- 帧 ID 在该类型的取值范围内（标准 11 位，扩展 29 位），接收过滤器的类型同样受检
- **`timeout_ms >= period_ms * 2`**：留出一个周期的余量，否则数据刚发出就会被判过期
- 同一帧组内两个设备的字节区间不得重叠，同一设备不得重复注册（同总线或跨总线）

### YAML configuration

```yaml
modules:
  # Define devices before the manager; bind their instance names in the expression.
  - module: scu-hotpot/CanManager
    id: can_manager
    args:
      - can_buses: '{CanManager::CANBus::Classic(fdcan1, {&motor1, &motor2}, "fdcan1")}'
      - period_ms: 1
      - task_stack_depth: 2048
      - task_priority: LibXR::Thread::Priority::HIGH
      - start_thread: true
```

### 示例

```cpp
// 定义设备
MotorDevice motor1(...);
SensorDevice sensor1(...);

// 创建 CanManager
CanManager can_mgr(
  {
    CanManager::CANBus::Classic(fdcan1, {&motor1, &sensor1}, "fdcan1"),
    CanManager::CANBus::FD(fdcan2, {&motor2}, "fdcan2")
  },
  10,  // 10ms 周期
  1024,
  LibXR::Thread::Priority::HIGH,
  false  // 不自动启动线程
);

// 手动启动：注册接收回调 + 启动周期任务，两者都是幂等的
can_mgr.Start();
```

### 由外部调度发送

需要自己掌握发送时机（例如与控制环同步、或在宿主环境里做单步测试）时，不要调用
`Start()`，改用：

```cpp
can_mgr.RegisterCallbacks();  // 只注册接收与错误回调，不建线程
// ... 在你自己的周期里：
can_mgr.SendOnce();           // 执行一个发送周期
```

`Start()`、`RegisterCallbacks()`、`StartThread()` 都可以重复调用，重复调用不会重复注册
回调或重复建线程。

## 帧组共享语义

**重要安全约束**：同一帧组内设备的存活性相互耦合。

- 如果帧组包含设备 A、B、C，且它们共享帧 ID `0x200`
- 若设备 A 超时未更新，则整帧不发送，B 和 C 的数据也不会被发出
- 追加设备到已有帧组是**安全相关决策**，需要考虑：
  - 新设备的超时配置是否合理
  - 新设备超时是否应该阻塞其他成员的发送
  - 是否应该为关键设备使用独立的帧 ID

### 设计建议

- **关键控制命令**：使用独立的帧 ID，避免被其他设备的超时阻塞
- **相关功能的设备**：可以共享帧，利用"整体有效或整体不发"的语义
- **超时配置**：同一帧组内的设备超时时长应该相近，避免某个设备频繁阻塞其他成员

## Bus-off 处理

CanManager 自动跟踪每条总线的 bus-off 状态：

- **权威来源**：每个发送周期调用 `CAN::GetErrorState()`，以控制器的 `bus_off` 位为准。
  恢复也靠它：控制器自动重新入网后，下一个周期立刻恢复发送。
- **兜底路径**：驱动未实现 `GetErrorState()`（返回 `NOT_SUPPORT`）时，改用 `Type::ERROR`
  帧回调维护的标记。收到 `CAN_ERROR_ID_BUS_OFF` 打标记停发；收到其他错误标识说明控制器
  已离开 bus-off（驱动的错误分类互斥），清标记恢复发送。CAN 没有“已恢复”这类错误标识，
  因此不存在等一个恢复通知的做法。
- **错误帧挂在经典链上**：驱动把错误帧按 `ClassicPack` 派发，FD 总线也是如此，所以错误
  回调注册在经典订阅链，而不是 FD 链。
- **发送闸门**：bus-off 期间只停发该条总线的全部帧，其他总线照常发送；停发不计入
  `send_error_count`。
- **计数**：`bus_off_count` 只在 false -> true 的进入边沿累加，持续处于 bus-off 不会反复累加。
- **不干预硬件**：CanManager 不对控制器执行复位或恢复触发，由底层驱动或外部逻辑处理

## 诊断与监控

CanManager 实现了 `OnMonitor()` 接口，上报以下诊断信息：

- **send_error_count**: 发送失败次数（AddMessage 返回 FULL 的次数）
- **bus_off_count**: 每条总线的 bus-off 进入次数
- **current_state**: 每条总线的当前状态（OFF 或 ACTIVE）

仅在数值发生变化时打印，避免每个监控周期刷屏。也可以直接查询：

```cpp
uint32_t errors = can_mgr.GetSendErrorCount();
uint32_t offs   = can_mgr.GetBusOffCount("fdcan1");  // 别名不存在返回 0
bool     is_off = can_mgr.IsBusOff("fdcan1");        // 别名不存在返回 false
```

## Template Arguments

None

## Depends

None

## 实现细节

### 数据结构

- **LockFreeList**：用于管理总线、设备、帧组的链表，支持无锁遍历
- **命令槽**：每个设备内部使用原子操作实现的单读单写槽（seqlock），读到撕裂快照会失败而
  不是返回半新半旧的数据
- **帧载荷**：每个周期在栈上零初始化一块 64 字节缓冲，各成员按偏移写入；不保留跨周期状态，
  因此未占用的字节恒为 0
- **帧长**：默认由"最高被占用的字节"推出。定长帧协议（DJI 电调、达妙一拖四）的设备用
  `TxSpec::min_frame_length` 声明整帧必须多长，帧组取所有成员声明值中的最大者；只挂了
  两台电机的 8 字节定长帧因此仍以 DLC=8 发出，补出的字节为 0
- **生命周期**：设备与 CAN/FDCAN 控制器 都必须活得比 CanManager 长。管理器不
  提供析构函数，也不注销回调——它是常驻模块，不支持销毁后重建

### 线程模型

- **周期任务**：单线程遍历所有总线和帧组，执行超时判定和帧发送
- **接收回调**：在中断上下文中调用，直接路由到设备的 `OnRxFrame()`
- **无锁设计**：发送线程与设备的写入线程通过原子操作协调，无需互斥锁
- **时刻采样**：每个成员的当前时刻在读完它的快照**之后**采样，保证 `published_at <= now`。
  反过来（进周期时统一采一次）会让周期执行途中由中断写入的命令出现 `published_at > now`，
  被时间戳的回绕语义算成一个巨大的年龄，最新鲜的数据反而被判超时

### 性能考虑

- **FD 长度取整**：自动按 CAN FD 合法档位（0-8, 12, 16, 20, 24, 32, 48, 64）向上取整，
  取整补出的字节为 0；`min_frame_length` 撑起的长度同样要过这一步
- **帧缓冲清零**：未占用的字节保持为 0，避免发送随机数据
- **错误计数**：AddMessage 返回 FULL 时只计数，不影响其他帧组的发送；成员超时属于"本周期
  无数据可发"，不计入发送失败

## 宿主测试

`tests/` 下是一套 GoogleTest 宿主测试，假外设继承 LibXR 的 `CAN`/`FDCAN` 抽象基类，因此
走的是驱动里真实的订阅链与过滤器求值逻辑：

```bash
cmake -S src/targets/h723-demo/xr/Modules/scu-hotpot/CanManager/tests -B build/can_manager_tests
cmake --build build/can_manager_tests
ctest --test-dir build/can_manager_tests --output-on-failure
```

需要 GoogleTest 与支持 C++23 的编译器；可用 `-DLIBXR_SOURCE_DIR=/path/to/libxr` 指定源码路径。测试用 `RegisterCallbacks()` + `SendOnce()` 单步
驱动发送，不启动线程（`none` 端口的 `Thread::Create` 会同步执行线程体且永不返回）。

## 共享载荷 codec

`WriteCommandToSlot` 直接使用 `wire::FixedSize<T>`、`wire::EncodedSize<T>` 和
checked `wire::Encode`。类型必须可平凡复制、编码非零且不超过 64 字节；设备槽和
总线拓扑继续限制实际容量。变长类型在实例化缓冲前被拒绝，编码失败不提交槽或
刷新时间戳。`TxSpec::endian` 和 `GetTxEndian()` 使用 `wire::Endian`。
普通聚合自动编码，特殊布局定义类型外 `wire::Codec<T>`；选字段使用 `wire::Schema<T>`。
后端由 `WIRE_BACKEND=zpp|pfr` 统一选择，不得在 translation unit 间混用。
旧成员接口、传输 selector 和字段端序 helper 已删除，直接消费者需迁移源码。
构建显式传播 `LibHT::serialization`；调度、拓扑、超时和 bus-off 行为保持原契约。

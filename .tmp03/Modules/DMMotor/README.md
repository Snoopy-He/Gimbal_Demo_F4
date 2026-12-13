# DMMotor 模块

达妙（DM）关节电机的 CAN 控制与反馈发布模块，作为 `CanManager` 的一个总线设备接入。

## 概述

支持达妙电机的三种控制模式，一个实例固定属于其中一种（构造时选定，运行期不可切换）：

- **MIT 模式**：位置 + 速度 + Kp/Kd + 前馈力矩的阻抗控制，每台电机一条独立帧
- **一拖四模式**：电流控制，4 台电机共享一条控制帧
- **位置速度模式**：位置环 + 速度环 + 力矩上限，发送与反馈共用一个标识

支持的型号（差别只在扭矩常数，自带减速比均为 1:1）：

| 型号 | 扭矩常数 |
|------|----------|
| DM_J4310_2EC | 0.276 Nm/A |
| DM_S3519_1EC | 0.37 Nm/A |
| DM_J4340_2EC | 0.58 Nm/A |
| DM_J8009_2EC | 1.2 Nm/A |

模块自身不持有 CAN 外设。它继承 `Module::CanManager::CanBusDevice`，构造时声明自己占用
哪一帧的哪几个字节，之后只往命令槽里写数据；组帧、周期发送与超时门控由 `CanManager`
完成，接收方向由 `CanManager` 把匹配的帧派发到 `OnRxFrame()`。

## 与 CanManager 的分工

- **发送契约在构造时定型**：`TxSpec`（帧 ID、偏移、长度、字节序、超时）由构造参数算出
  并传给基类，运行期不变。
- **命令槽是"最新值"语义**：写入覆盖上一次的值，`CanManager` 按周期取快照发送。这也是
  一次性模式帧需要闩锁的原因，见下文。
- **超时门控是整帧粒度**：帧内任一成员的命令过期，整帧本周期不发。
- **控制帧固定 8 字节**：三种模式都用 `TxSpec::min_frame_length` 声明这一点。一拖四每台
  只占 2 字节，否则帧长由"最高被占用的字节"推出，挂一台电机的帧会以 DLC=2 发出去，板卡
  不认；未占用的槽位为 0，也就是零电流。
- **接收过滤器**只匹配 `feedback_id` 这一个标识。

各模式的发送与接收契约：

| 模式 | 发送 ID | 偏移 | 长度 | 字节序 | `feedback_id` 约束 |
|------|---------|------|------|--------|--------------------|
| MIT | 电机 ID（1-15） | 0 | 8 | 与字节序无关（位域） | 1-0x7FF，自由配置 |
| 一拖四 | ID 1-4 → 0x200；ID 5-8 → 0x1FF | `((id-1)%4)*2` | 2 | 大端 | 必须为 `0x200 + 电机 ID` |
| 位置速度 | `0x2A0 + 电机 ID`（ID 1-8） | 0 | 8 | 小端 | 必须为 `0x2A0 + 电机 ID` |

约束不满足会在构造时 `REQUIRE` 失败——这些是配置错误，不该留到运行期。

## 单位约定

所有公开接口都以**输出轴**为准（rad、rad/s、Nm）。协议里的物理量在电机自带减速箱的
输出端，两者之间用 `additional_ratio = actual_total_ratio / stock_ratio` 换算：

- 位置：`电机侧 = (输出轴 - init_pos_degree) * additional_ratio`
- 速度：同上，不带偏置
- 力矩：`电机侧 = 输出轴 / additional_ratio`

命令与反馈共用这一套换算，所以两个方向在同一个坐标系里。**例外是 MIT 的 `kp`/`kd`**：
阻抗律在电机内部按电机侧单位执行，这两个增益原样透传，不做任何折算。

## YAML configuration

```yaml
- id: PitchMotor
  name: DMMotor
  constructor_args:
    motor_id: 1
    feedback_id: 0x11
    motor_type: DMMotor::MotorType::DM_J4310_2EC
    control_mode: DMMotor::ControlMode::ONE_TO_FOUR
    actual_total_ratio: 10.0
    init_pos_degree: 0.0
    p_max: 12.5
    v_max: 30.0
    t_max: 12.5
    feedback_topic_name: "/pitch/fb"
    command_topic_name: "/pitch/cmd"
    command_timeout_ms: 100
```

## 使用示例

### MIT 模式

```cpp
#include "CanManager.hpp"
#include "DMMotor.hpp"

DMMotor joint(
  hw, app,
  1,                                 // 电机 ID（= 发送 CAN 标识）
  0x11,                              // 反馈 ID（主机 ID，电机侧配置）
  DMMotor::MotorType::DM_J4310_2EC,
  DMMotor::ControlMode::MIT,
  10.0f,                             // 实际总减速比
  0.0f,                              // 初始位置（度）
  12.5f,                             // p_max（rad，电机侧）
  30.0f,                             // v_max（rad/s，电机侧）
  10.0f,                             // t_max（Nm，电机侧）
  "/joint/feedback",
  "/joint/command",
  100                                // 命令超时（ms）
);

CanManager can_mgr(
  hw, app, {{"fdcan1", CanManager::FrameKind::CLASSIC, {&joint}}},
  10, 1024, LibXR::Thread::Priority::HIGH, false
);
can_mgr.Start();

joint.Enable();                                        // 一次性模式帧
// 等电机回一帧使能状态的反馈，或等 100ms 让模式帧发出去，再下控制命令
joint.SetMITCommand(1.57f, 0.0f, 10.0f, 0.5f, 0.0f);   // 位置/速度/Kp/Kd/前馈力矩
```

### 一拖四模式

```cpp
// 反馈 ID 必须是 0x200 + 电机 ID
DMMotor m1(hw, app, 1, 0x201, DMMotor::MotorType::DM_J4310_2EC,
           DMMotor::ControlMode::ONE_TO_FOUR, 1.0f, 0.0f, 12.5f, 30.0f, 10.0f,
           "/m1/feedback", "/m1/command", 100);
DMMotor m2(hw, app, 2, 0x202, DMMotor::MotorType::DM_J4310_2EC,
           DMMotor::ControlMode::ONE_TO_FOUR, 1.0f, 0.0f, 12.5f, 30.0f, 10.0f,
           "/m2/feedback", "/m2/command", 100);

CanManager can_mgr(
  hw, app, {{"fdcan1", CanManager::FrameKind::CLASSIC, {&m1, &m2}}},
  10, 1024, LibXR::Thread::Priority::HIGH, false
);
can_mgr.Start();

m1.SetCurrent(1.5f);     // 1.5 A
m1.SetTorque(0.4f);      // 输出轴力矩，内部按扭矩常数换成电流
m2.SetRawCurrent(150);   // 原始值，1 LSB = 0.01 A
```

`p_max`/`v_max`/`t_max` 在非 MIT 模式下不参与编码，但仍必须是有限正数——它们是构造契约
的一部分，填 0 会 `REQUIRE` 失败。

### 位置速度模式

```cpp
DMMotor axis(hw, app, 1, 0x2A1, DMMotor::MotorType::DM_J4310_2EC,
             DMMotor::ControlMode::POSITION_VELOCITY, 10.0f, 0.0f,
             12.5f, 30.0f, 10.0f, "/axis/feedback", "/axis/command", 100);

axis.SetPositionVelocity(1.57f, 0.5f, 1.0f);   // 位置/速度/力矩上限
```

### 通过命令 topic 下发

命令 topic 的负载是 `DMMotor::ControlCommand`，`kind` 决定走哪条路径：

```cpp
LibXR::Topic cmd = LibXR::Topic::CreateTopic<DMMotor::ControlCommand>("/joint/command");

DMMotor::ControlCommand enable{.kind = DMMotor::CommandKind::ENABLE};
cmd.Publish(enable);

DMMotor::ControlCommand control{.kind = DMMotor::CommandKind::CONTROL,
                                .position_rad = 1.57f,
                                .velocity_rad_per_sec = 0.0f,
                                .kp = 10.0f,
                                .kd = 0.5f,
                                .torque_nm = 0.0f};
cmd.Publish(control);
```

`CONTROL` 按当前模式分发：MIT 用全部五个字段；一拖四只用 `torque_nm`（走 `SetTorque`）；
位置速度用 `position_rad`/`velocity_rad_per_sec`/`torque_nm`（力矩为上限）。

## API 参考

### 构造函数

```cpp
DMMotor(
  LibXR::HardwareContainer& hw,
  LibXR::ApplicationManager& app,
  uint16_t motor_id,                // MIT: 1-15；一拖四/位置速度: 1-8
  uint16_t feedback_id,             // 见上文的模式约束
  MotorType motor_type,
  ControlMode control_mode,
  float actual_total_ratio,         // 实际总减速比，必须为有限正数
  float init_pos_degree,            // 输出轴位置的零点偏置（度）
  float p_max,                      // MIT 位置量程（rad），必须为有限正数
  float v_max,                      // MIT 速度量程（rad/s），必须为有限正数
  float t_max,                      // MIT 力矩量程（Nm），必须为有限正数
  const char* feedback_topic_name,  // 反馈 topic（SolvedFeedback）
  const char* command_topic_name,   // 命令 topic（ControlCommand）
  uint32_t command_timeout_ms       // 命令超时（ms），必须大于 0
);
```

`hw` 目前不被使用，保留它是为了与其它模块的构造签名一致。`p_max`/`v_max`/`t_max` 要与
电机上位机里配置的量程一致，否则 MIT 的压缩编解码整体偏移。

### 控制接口

```cpp
// MIT：位置/速度/增益/前馈力矩一次写全
LibXR::ErrorCode SetMITCommand(float position_rad, float velocity_rad_per_sec,
                               float kp, float kd, float torque_nm);

// 力矩。MIT 沿用上一次的位置/速度/增益只换前馈力矩；一拖四按扭矩常数换成电流；
// 位置速度模式里力矩只是上限，不能单独下发，返回 NOT_SUPPORT
LibXR::ErrorCode SetTorque(float torque_nm);

// 一拖四：电流（A）与原始值（1 LSB = 0.01 A）
LibXR::ErrorCode SetCurrent(float current_amp);
LibXR::ErrorCode SetRawCurrent(int16_t command);

// 位置速度：max_torque_nm 为非负上限
LibXR::ErrorCode SetPositionVelocity(float position_rad, float velocity_rad_per_sec,
                                     float max_torque_nm);

// 一次性模式帧，仅 MIT 模式支持
LibXR::ErrorCode Enable();
LibXR::ErrorCode Disable();
LibXR::ErrorCode ClearError();

// 停机，行为按模式区分，见下文
LibXR::ErrorCode Stop();
```

返回码约定：

| 返回码 | 含义 | 是否计入 `GetInvalidCommandCount()` |
|--------|------|-------------------------------------|
| `OK` | 已写入命令槽 | 否 |
| `NOT_SUPPORT` | 该接口不属于当前模式 | 是 |
| `ARG_ERR` | 非有限值，或力矩上限为负 | 是 |
| `BUSY` | 命令槽里还压着一帧模式报文（`Disable()`/`Stop()` 例外，永不返回） | **否** |
| `STATE_ERR` | 位置速度模式下 `Stop()` 但从未收到反馈 | 是 |

`BUSY` 不计入无效命令：那不是调用方的错误，而是模式帧还没轮到发送，下个周期重试即可。
超量程的位置/速度/力矩按量程饱和，不视为错误——物理上要不到的量给到最大即可，整帧停发
反而更危险。

### 一次性模式帧与闩锁

使能、失能、清错是一次性报文（`FF FF FF FF FF FF FF FC/FD/FB`），但 `CanManager` 的命令
槽是周期重发的"最新值"语义。为了让模式帧确实发出去一次、又不至于一直重发，模块用一个
闩锁：

1. `Enable()`/`Disable()`/`ClearError()` 把模式帧写进槽里，记下时间戳；
2. 闩锁期间控制类写入一律返回 `BUSY`，不会把模式帧顶掉；
3. 收到确认状态的反馈（使能 → `ENABLED`，失能 → `DISABLED`，清错 → 两者之一）就立刻
   开锁；
4. 没有反馈时最多锁 `command_timeout_ms`，保证不会永久卡住。取这个值是因为过了它槽里的
   模式帧已经算过期、`CanManager` 本来就不会再发，继续占着槽只是白挡控制命令；而
   `CanManager` 要求 `timeout_ms >= period_ms * 2`，所以这段窗口至少有两个发送时机。
5. 闩锁期间再写一帧模式报文返回 `BUSY`——命令槽只有一格，写进去会把还没发出去的那帧整帧
   覆盖掉，使能/清错就这么静默丢失。**失能是唯一的例外**：停机不能被任何东西挡住，而
   "覆盖掉一帧待发的使能/清错、改成失能"恰好就是想要的结果。`Stop()` 在 MIT 模式下就是
   `Disable()`，因此同样不会被挡。

`IsModeFramePending()` 可以查询闩锁状态，`IsEnableRequested()` 查询最近一次使能/失能的
意愿。`ClearError()` 不改变使能意愿。

### Stop() 的模式差异

- **MIT**：等价于 `Disable()`。单个命令槽没法先发零力矩再发失能，直接失能更可靠。
- **一拖四**：写 0 电流。
- **位置速度**：把**当前实测位置**作为目标、速度 0、力矩上限沿用上一次的值——所以关节
  停在原地。若从未收到过反馈则返回 `STATE_ERR` 并计入无效命令：此时目标位置未知，下发
  0 会让关节猛回零点。

### 诊断接口

```cpp
uint16_t GetMotorId() const;
uint16_t GetFeedbackId() const;
ControlMode GetControlMode() const;
uint32_t GetInvalidCommandCount() const;   // 被拒绝的命令数
uint32_t GetInvalidFrameCount() const;     // 长度不足的反馈帧数
bool IsFeedbackReceived() const;
bool IsEnableRequested() const;
bool IsModeFramePending() const;
static const ModelSpec& GetModelSpec(MotorType type);
static Status DecodeStatus(uint8_t raw);
```

`OnMonitor()` 只在状态变化时上报，不会每周期刷屏：

- `rejected commands=x, malformed frames=y`：两个计数任一变化时
- `feedback never received` / `feedback timeout` / `feedback recovered`：500ms 门限
- `status=n`：电机状态码变化时（位置速度模式没有状态字段，不上报）
- `enable mismatch, want=x got=y` / `enable state agrees again`：仅 MIT 模式

### 消息结构

```cpp
struct ControlCommand {
  CommandKind kind = CommandKind::CONTROL;  // CONTROL / ENABLE / DISABLE / CLEAR_ERROR
  float position_rad = 0.0f;
  float velocity_rad_per_sec = 0.0f;
  float kp = 0.0f;          // 仅 MIT，电机侧增益，0-500
  float kd = 0.0f;          // 仅 MIT，电机侧增益，0-5
  float torque_nm = 0.0f;   // MIT 为前馈力矩，位置速度模式为力矩上限
};

struct SolvedFeedback {
  float position_rad;             // 输出轴位置（rad）
  float velocity_rad_per_sec;     // 输出轴角速度（rad/s）
  float torque_nm;                // 输出轴力矩（Nm）
  uint8_t mos_temperature_c;
  uint8_t rotor_temperature_c;
  Status status;
  ControlMode control_mode;
  bool enabled;
  bool status_valid;              // 位置速度模式的反馈帧没有状态字段，此位为 false
  bool mos_temperature_valid;
  bool rotor_temperature_valid;   // 只有 MIT 反馈带转子温度
};
```

`status_valid == false` 时 `status` 是 `UNKNOWN`、`enabled` 是 `false`，两者都不代表电机
真的失能，只是这一帧里没有这个信息。

### 状态码

| 值 | 枚举 | 含义 |
|----|------|------|
| 0x0 | `DISABLED` | 失能 |
| 0x1 | `ENABLED` | 使能 |
| 0x8 | `OVERVOLTAGE` | 超压 |
| 0x9 | `UNDERVOLTAGE` | 欠压 |
| 0xA | `OVERCURRENT` | 过电流 |
| 0xB | `MOS_OVERTEMPERATURE` | MOS 过温 |
| 0xC | `COIL_OVERTEMPERATURE` | 线圈过温 |
| 0xD | `COMMUNICATION_LOST` | 通讯丢失 |
| 0xE | `OVERLOAD` | 过载 |
| 0xFF | `UNKNOWN` | 手册未定义的状态码 |

表外的值统一归为 `UNKNOWN`，不会把任意字节强转成枚举。

## 协议格式

### MIT 模式

**命令帧（8 字节，位域打包，与总线字节序无关）**：CAN 标识 = 电机 ID。

| 字节 | 内容 |
|------|------|
| 0 | 位置高 8 位 |
| 1 | 位置低 8 位 |
| 2 | 速度高 8 位 |
| 3 | 速度低 4 位 << 4 \| Kp 高 4 位 |
| 4 | Kp 低 8 位 |
| 5 | Kd 高 8 位 |
| 6 | Kd 低 4 位 << 4 \| 力矩高 4 位 |
| 7 | 力矩低 8 位 |

位置是 16 位无符号压缩值（区间 `[-p_max, p_max]`），速度、Kp、Kd、力矩都是 12 位：速度
区间 `[-v_max, v_max]`、力矩 `[-t_max, t_max]`、Kp `[0, 500]`、Kd `[0, 5]`。编码用截断，
与达妙参考实现一致。

**反馈帧（8 字节）**：

| 字节 | 内容 |
|------|------|
| 0 | 状态码 << 4 \| 电机 ID |
| 1-2 | 位置（16 位） |
| 3 + 4 高 4 位 | 速度（12 位） |
| 4 低 4 位 + 5 | 力矩（12 位） |
| 6 | MOS 温度（°C） |
| 7 | 转子温度（°C） |

多台电机可以共用同一个主机反馈标识，所以首字节低 4 位不等于本机电机 ID 的帧被**静默
忽略**，不计入坏帧。

### 一拖四模式

这一套标识与 DJI M3508/M2006 完全重合（发送 0x200/0x1FF、反馈 `0x200 + ID`），所以**一拖
四板卡不能与 DJI 电调共用一条总线**：两边的电流标度不同，同一帧会被双方各自解读。ID 撞在
同一个槽位上时 `CanManager` 会在构造期报字节区间重叠；ID 不撞的情况不会报错，但依然是错
的配置。

**命令帧（8 字节，大端）**：ID 1-4 在 0x200，ID 5-8 在 0x1FF。

| 字节 | 内容 |
|------|------|
| 0-1 | 帧内第 1 台电机的电流（int16，1 LSB = 0.01 A） |
| 2-3 | 第 2 台 |
| 4-5 | 第 3 台 |
| 6-7 | 第 4 台 |

**反馈帧（8 字节，大端）**：标识 `0x200 + 电机 ID`。

| 字节 | 内容 |
|------|------|
| 0-1 | 单圈位置（0-8191） |
| 2-3 | 转速（RPM，有符号） |
| 4-5 | 力矩（int16，1 LSB = 0.01 Nm） |
| 6 | 温度（°C） |
| 7 | 错误码 |

错误码 0 表示无错误，模块把它映射成 `Status::ENABLED`；非 0 的值按状态码表解码，此时
`enabled` 为 `false`。这一帧不含转子温度，`rotor_temperature_valid` 为 `false`。

单圈位置在模块内展开成连续角度：相邻两帧跳变超过半圈（4096 线）即判为一次回绕，第一帧
的位置作为原点。

### 位置速度模式

发送与反馈共用标识 `0x2A0 + 电机 ID`，两个方向都是 8 字节小端：

| 字节 | 内容 |
|------|------|
| 0-3 | 位置（int32，1 LSB = 0.01°） |
| 4-5 | 速度（int16，1 LSB = 0.01°/s） |
| 6-7 | 力矩（int16，1 LSB = 0.01 Nm，命令方向是上限） |

角度换算用就近取整而不是截断，避免弧度到度的浮点误差整体少报一个 LSB。这一帧没有状态与
温度字段，所以 `status_valid`、`mos_temperature_valid`、`rotor_temperature_valid` 都是
`false`。

## 故障排查

**构造时 `REQUIRE` 失败**
电机 ID 越界、`feedback_id` 与模式要求的值不符（一拖四要 `0x200 + ID`，位置速度要
`0x2A0 + ID`）、超时为 0、减速比或三个量程非有限/非正。

**`DMMotor[n]: feedback never received` / `feedback timeout`**
反馈超过 500ms 没来。检查 CAN 连接、电机上电、波特率、`feedback_id` 是否与电机上位机里
配置的主机 ID 一致。MIT 模式下这个 ID 是电机侧自由配置的，不是算出来的。

**`DMMotor[n]: rejected commands=x, malformed frames=y`**
`rejected commands` 增长说明有调用方用错了模式的接口，或给了非有限值；
`malformed frames` 增长说明这个反馈 ID 上落了长度不足 8 字节的帧。

**控制命令一直返回 `BUSY`**
模式帧闩锁没开。要么电机没回反馈（检查通讯），要么调用方在 100ms 的保持窗口内高频重试。
`IsModeFramePending()` 可以确认。

**`DMMotor[n]: enable mismatch, want=1 got=0`**
已经发过使能，但电机仍报失能。常见原因是电机处于错误状态（先 `ClearError()`）、供电不足，
或母线电压不在范围内。

**MIT 位置/力矩整体偏移**
`p_max`/`v_max`/`t_max` 与电机上位机里的量程不一致。这三个值只做压缩编解码的标尺，填错
不会报错，只会让所有数值成比例偏。

**一拖四命令互相覆盖**
同一控制帧内的电机 ID 重复。ID 1-4 共享 0x200，5-8 共享 0x1FF，槽位偏移是
`((ID-1)%4)*2`。另外同帧的电机应配置相同的 `command_timeout_ms`，否则最短的那个决定整帧
的存活时间。

**`Stop()` 返回 `STATE_ERR`**
位置速度模式下还没收到过任何反馈，无法知道该守在哪个位置。先确认反馈通路再停机。

## 宿主测试

`tests/` 下是一套不依赖硬件的 GoogleTest 用例（71 个），覆盖三种模式的 `TxSpec` 与过滤器、
MIT 位域编解码的逐字节结果、一拖四电流编码与圈数展开、位置速度模式的小端往返、模式帧
字节与闩锁行为、`Stop()` 的模式差异、单位换算的减速比不变性、坏帧与无效命令计数。

```bash
cmake -S tests -B build/tests
cmake --build build/tests
ctest --test-dir build/tests --output-on-failure
```

需要 C++23（`CanBusDevice` 使用了 `std::byteswap`）与本仓库布局下的
`Middlewares/Third_Party/LibXR`。

## 依赖

- `scu-hotpot/CanManager`
- `LibXR::CAN`、`LibXR::Topic`、`LibXR::Application`

## 许可证

参见项目根目录的 LICENSE 文件。

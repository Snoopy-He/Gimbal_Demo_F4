# DMMotor 模块

达妙（DM）关节电机的 CAN 控制与反馈发布模块，作为 `CanManager` 的一个总线设备接入。


## XRobot 1.0 接口与单位

当前源码和测试采用以下参数与协议：J4310/J4340/J8009/J10010L 自带减速比分别为 10/40/9/10；扭矩常数分别为 0.714286/3/1/0 Nm/A。一拖四发送 ID 为 0x3FE/0x4FE，反馈为 0x300+ID，电流分辨率为 20.5/16384 A，SetCurrent 饱和范围为 ±20.5 A。位置保留编码器绝对展开值和配置偏置。

位置速度命令为两个小端 IEEE754 float（rad、rad/s），公开接口只接收位置和速度，不提供帧中不存在的力矩上限；该模式支持使能/失能/清错模式帧。一拖四反馈的 RPM 转换为输出轴 rad/s，包括外加减速比。所有模式输出位置为 rad、速度为 rad/s、力矩为 Nm。J10010L 不支持一拖四，构造会拒绝该组合；其扭矩常数保留 0，原生 MIT/位置速度不使用该常数。

构造默认值以头文件为准，`torque_per_amp=-1.0f` 表示使用型号表，正值覆盖型号常数。总线设备必须先构造，之后用 `CANBus::Classic/FD` 绑定控制器并启动管理器。

## 概述

支持达妙电机的三种控制模式，一个实例固定属于其中一种（构造时选定，运行期不可切换）：

- **MIT 模式**：位置 + 速度 + Kp/Kd + 前馈力矩的阻抗控制，每台电机一条独立帧
- **一拖四模式**：电流控制，4 台电机共享一条控制帧
- **位置速度模式**：位置/速度控制，命令与原生反馈分别使用发送 ID 和主机 ID

支持的型号及预置参数：

| 型号 | 自带减速比 | 一拖四扭矩常数 | 一拖四 |
|---|---:|---:|---|
| DM_J4310_2EC | 10 | 0.714286 Nm/A | 支持 |
| DM_J4340_2EC | 40 | 3 Nm/A | 支持 |
| DM_J8009_2EC | 9 | 1 Nm/A | 支持 |
| DM_J10010L_2EC | 10 | 0（原生模式不使用） | 不支持 |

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
| MIT | 电机 ID（0-15） | 0 | 8 | 与字节序无关（位域） | 0-0x7FF，自由配置 |
| 一拖四 | ID 1-4 → 0x3FE；ID 5-8 → 0x4FE | `((id-1)%4)*2` | 2 | 小端 | 必须为 `0x300 + 电机 ID` |
| 位置速度 | `0x100 + 电机 ID`（ID 0-0x6FF） | 0 | 8 | 小端 | 0-0x7FF，自由配置 |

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
modules:
  - module: scu-hotpot/DMMotor
    id: joint
    args:
      - motor_id: 1
      - feedback_id: 0x11
      - motor_type: DMMotor::MotorType::DM_J4310_2EC
      - control_mode: DMMotor::ControlMode::MIT
      - actual_total_ratio: 10.0f
      - init_pos_degree: 0.0f
      - p_max: 12.5f
      - v_max: 30.0f
      - t_max: 10.0f
      - feedback_topic_name: "/joint/feedback"
      - command_topic_name: "/joint/command"
      - command_timeout_ms: 100
      - torque_per_amp: -1.0f
```

## 使用示例

### MIT 模式

```cpp
#include "CanManager.hpp"
#include "DMMotor.hpp"

DMMotor joint(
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
  {CanManager::CANBus::Classic(fdcan1, {&joint}, "fdcan1")},
  10, 1024, LibXR::Thread::Priority::HIGH, false
);
can_mgr.Start();

joint.Enable();                                        // 一次性模式帧
// 等电机回一帧使能状态的反馈，或等 100ms 让模式帧发出去，再下控制命令
joint.SetMITCommand(1.57f, 0.0f, 10.0f, 0.5f, 0.0f);   // 位置/速度/Kp/Kd/前馈力矩
```

### 一拖四模式

```cpp
// 反馈 ID 必须是 0x300 + 电机 ID
DMMotor m1(1, 0x301, DMMotor::MotorType::DM_J4310_2EC,
           DMMotor::ControlMode::ONE_TO_FOUR, 10.0f, 0.0f, 12.5f, 30.0f, 10.0f,
           "/m1/feedback", "/m1/command", 100);
DMMotor m2(2, 0x302, DMMotor::MotorType::DM_J4310_2EC,
           DMMotor::ControlMode::ONE_TO_FOUR, 10.0f, 0.0f, 12.5f, 30.0f, 10.0f,
           "/m2/feedback", "/m2/command", 100);

CanManager can_mgr(
  {CanManager::CANBus::Classic(fdcan1, {&m1, &m2}, "fdcan1")},
  10, 1024, LibXR::Thread::Priority::HIGH, false
);
can_mgr.Start();

m1.SetCurrent(1.5f);     // 1.5 A
m1.SetTorque(0.4f);      // 输出轴力矩，内部按扭矩常数换成电流
m2.SetRawCurrent(150);   // 原始值，1 LSB = 20.5/16384 A
```

`p_max`/`v_max`/`t_max` 用于原生反馈，位置速度命令还校验位置/速度量程，均必须是有限正数——它们是构造契约
的一部分，填 0 会 `REQUIRE` 失败。

### 位置速度模式

```cpp
DMMotor axis(1, 0x2A1, DMMotor::MotorType::DM_J4310_2EC,
             DMMotor::ControlMode::POSITION_VELOCITY, 10.0f, 0.0f,
             12.5f, 30.0f, 10.0f, "/axis/feedback", "/axis/command", 100);

axis.SetPositionVelocity(1.57f, 0.5f);         // 输出轴 rad、rad/s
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
位置速度仅用 `position_rad`/`velocity_rad_per_sec`，忽略 `torque_nm`。

## API 参考

### 构造函数

```cpp
DMMotor(
  uint16_t motor_id,                // MIT: 0-15；一拖四: 1-8；位置速度: 0-0x6FF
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
  uint32_t command_timeout_ms,      // 命令超时（ms），必须大于 0
  float torque_per_amp = -1.0f       // 一拖四可覆盖型号常数；J10010L 不支持该模式
);
```

`p_max`/`v_max`/`t_max` 要与
电机上位机里配置的量程一致，否则 MIT 的压缩编解码整体偏移。

### 控制接口

```cpp
// MIT：位置/速度/增益/前馈力矩一次写全
LibXR::ErrorCode SetMITCommand(float position_rad, float velocity_rad_per_sec,
                               float kp, float kd, float torque_nm);

// 力矩。MIT 沿用上一次的位置/速度/增益只换前馈力矩；一拖四按扭矩常数换成电流；
// 位置速度协议无力矩字段，返回 NOT_SUPPORT
LibXR::ErrorCode SetTorque(float torque_nm);

// 一拖四：电流（A）与原始值（1 LSB = 20.5/16384 A）
LibXR::ErrorCode SetCurrent(float current_amp);
LibXR::ErrorCode SetRawCurrent(int16_t command);

// 位置速度：输出轴 rad、rad/s，速度为非负幅度
LibXR::ErrorCode SetPositionVelocity(float position_rad, float velocity_rad_per_sec);

// 一次性模式帧，MIT 和位置速度原生协议支持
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
| `ARG_ERR` | 非有限值，或位置速度的速度为负 | 是 |
| `BUSY` | 命令槽里还压着一帧模式报文（`Disable()`/`Stop()` 例外，永不返回） | **否** |
| `STATE_ERR` | 位置速度模式下 `Stop()` 但从未收到反馈 | 是 |

`BUSY` 不计入无效命令：那不是调用方的错误，而是模式帧还没轮到发送，下个周期重试即可。
MIT 命令按量程饱和；一拖四 SetCurrent 限幅 ±20.5 A。位置速度超量程返回 OUT_OF_RANGE 并保持上次命令，速度必须非负。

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
- **位置速度**：把**当前实测位置**作为目标、速度 0，保持目标位置，不承诺协议中没有的力矩上限。若从未收到过反馈则返回 `STATE_ERR` 并计入无效命令：此时目标位置未知，下发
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
- `status=n`：电机状态码变化时（MIT/位置速度使用同一原生反馈格式）
- `enable mismatch, want=x got=y` / `enable state agrees again`：仅 MIT 模式

### 消息结构

```cpp
struct ControlCommand {
  CommandKind kind = CommandKind::CONTROL;  // CONTROL / ENABLE / DISABLE / CLEAR_ERROR
  float position_rad = 0.0f;
  float velocity_rad_per_sec = 0.0f;
  float kp = 0.0f;          // 仅 MIT，电机侧增益，0-500
  float kd = 0.0f;          // 仅 MIT，电机侧增益，0-5
  float torque_nm = 0.0f;   // MIT 为前馈力矩；一拖四为力矩；位置速度忽略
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
  bool status_valid;              // 当前三种模式均为 true
  bool mos_temperature_valid;
  bool rotor_temperature_valid;   // MIT/位置速度为 true，一拖四为 false
};
```

原生反馈携带状态和两路温度；一拖四错误码 0 映射为 ENABLED，其余按状态表解码。

### 状态码

| 值 | 枚举 | 含义 |
|----|------|------|
| 0x0 | `DISABLED` | 失能 |
| 0x1 | `ENABLED` | 使能 |
| 0x3 | `OUTPUT_CALIBRATION_ANOMALY` | 输出轴校准异常 |
| 0x4 | `SENSOR_OUTPUT_ANOMALY` | 传感器输出异常 |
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

本模块一拖四使用 0x3FE/0x4FE 控制和 0x300+ID 反馈，与 DJI 的控制/反馈 ID 不同。总线组合仍需检查设备实际 ID 和槽位是否冲突。

**命令帧（8 字节，小端）**：ID 1-4 在 0x3FE，ID 5-8 在 0x4FE。

| 字节 | 内容 |
|------|------|
| 0-1 | 帧内第 1 台电机的电流（int16，1 LSB = 20.5/16384 A） |
| 2-3 | 第 2 台 |
| 4-5 | 第 3 台 |
| 6-7 | 第 4 台 |

**反馈帧（8 字节，大端）**：标识 `0x300 + 电机 ID`。

| 字节 | 内容 |
|------|------|
| 0-1 | 单圈位置（0-8191） |
| 2-3 | 转速（int16，1 LSB = 0.01 RPM） |
| 4-5 | 原始电流（int16，1 LSB = 20.5/16384 A），通过扭矩常数换算为 Nm |
| 6 | 温度（°C） |
| 7 | 错误码 |

错误码 0 表示无错误，模块把它映射成 `Status::ENABLED`；非 0 的值按状态码表解码，此时
`enabled` 为 `false`。这一帧不含转子温度，`rotor_temperature_valid` 为 `false`。

单圈位置在模块内展开成连续角度：相邻两帧跳变超过半圈（4096 线）即判为一次回绕，首帧保留绝对编码器位置，叠加 init_pos_degree 偏置，不自动归零。

### 位置速度模式

发送标识为 `0x100 + 电机 ID`，帧为 8 字节小端：

| 字节 | 内容 |
|---|---|
| 0-3 | 位置（IEEE754 float，电机侧 rad） |
| 4-7 | 速度（IEEE754 float，电机侧 rad/s） |

输出轴参数先按额外减速比和初始位置偏置换算。帧中没有力矩上限。反馈使用独立配置的主机 ID，格式与 MIT 的原生反馈一致（首字节 ID/状态，随后压缩位置、速度、力矩、MOS/转子温度），不是该发送帧的回显。

## 故障排查

**构造时 `REQUIRE` 失败**
电机 ID 越界、`feedback_id` 与模式要求的值不符（一拖四要 `0x300 + ID`，原生模式为合法标准主机 ID）、超时为 0、减速比或三个量程非有限/非正，或 J10010L 配置成一拖四。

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
同一控制帧内的电机 ID 重复。ID 1-4 共享 0x3FE，5-8 共享 0x4FE，槽位偏移是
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
- `LibXR::CAN`、`LibXR::Topic`

## 许可证

参见项目根目录的 LICENSE 文件。

## 载荷编解码

发送和反馈统一使用 `wire::Codec<T>` 与 checked `wire::Encode/Decode`，独立构建
显式链接 `LibHT::serialization`。线上原始类型与物理量反馈分离；对象 `sizeof`
不代表编码长度，保留原有标识、单位、量化、反馈有效性和长帧业务前缀策略。
`Wire.hpp` 定义普通电流/双 float/一拖四反馈，以及 MIT/原生反馈/模式常量的外部 codec；特殊位段采用共享 Msb0 原语。

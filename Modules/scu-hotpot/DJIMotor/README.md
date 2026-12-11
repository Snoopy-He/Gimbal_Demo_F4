# DJIMotor 模块

DJI RoboMaster 电机的 CAN 控制与反馈发布模块，作为 `CanManager` 的一个总线设备接入。

## 概述

支持三种 DJI RoboMaster 电机：

- **GM6020**：无刷云台电机
- **M3508**：带 C620 电调的无刷电机
- **M2006**：带 C610 电调的无刷电机

模块自身不持有 CAN 外设。它继承 `Module::CanManager::CanBusDevice`，在构造时声明自己
占用哪一帧的哪几个字节，之后只往命令槽里写数据；组帧、周期发送与超时门控全部由
`CanManager` 完成。反馈方向则由 `CanManager` 把匹配的帧派发到 `OnRxFrame()`。

## 与 CanManager 的分工

- **发送契约在构造时定型**：`TxSpec`（帧 ID、字节偏移、长度、字节序、超时）由构造参数
  算出并传给基类，运行期不再变化。
- **帧共享自动完成**：同一控制帧上的多个电机各占 2 字节，`CanManager` 按偏移合并。
- **控制帧固定 8 字节**：模块用 `TxSpec::min_frame_length` 声明这一点。否则帧长由"最高被
  占用的字节"推出，只挂两台电机的帧会以 DLC=4 发出去，电调不认；空出来的槽位为 0，对电调
  就是零电流。
- **超时门控是整帧粒度**：帧内任一成员的命令过期，整帧本周期不发。
- **字节序**：命令按大端写入，与 DJI 电调的约定一致。

## YAML configuration

```yaml
modules:
  - module: scu-hotpot/DJIMotor
    id: yaw_motor
    args:
      - id: 1
      - type: DJIMotor::MotorType::GM6020
      - actual_total_ratio: 1.0f
      - init_pos_degree: 0.0f
      - topic_name: "/yaw/fb"
      - torque_topic_name: "/yaw/cmd"
      - command_timeout_ms: 100
```

## 使用示例

```cpp
#include "CanManager.hpp"
#include "DJIMotor.hpp"

DJIMotor yaw_motor(
  1,                           // 电机 ID
  DJIMotor::MotorType::GM6020,
  1.0f,                        // 实际总减速比
  0.0f,                        // 初始位置（度）
  "/yaw/feedback",             // 反馈 topic（SolvedFeedback）
  "/yaw/command",              // 力矩命令 topic（float，单位 Nm）
  100                          // 命令超时（ms）
);

DJIMotor pitch_motor(2, DJIMotor::MotorType::GM6020, 1.0f, 0.0f,
                     "/pitch/feedback", "/pitch/command", 100);

CanManager can_mgr(
  {CanManager::CANBus::Classic(fdcan1, {&yaw_motor, &pitch_motor}, "fdcan1")},
  10,                          // 发送周期 10ms
  1024,
  LibXR::Thread::Priority::HIGH,
  false
);

can_mgr.Start();

yaw_motor.SetTorque(0.5f);        // 输出轴力矩，单位 Nm
pitch_motor.SetRawCommand(1000);  // 直接给原始电流命令
```

力矩也可以通过命令 topic 下发，负载是一个 `float`：

```cpp
LibXR::Topic yaw_command = LibXR::Topic::CreateTopic<float>("/yaw/command");
float torque = 0.5f;
yaw_command.Publish(torque);
```

## API 参考

### 构造函数

```cpp
DJIMotor(
  uint16_t id,                      // GM6020: 1-7；M3508/M2006: 1-8
  MotorType type,
  float actual_total_ratio,         // 实际总减速比，必须为有限正数
  float init_pos_degree,            // 编码器绝对位置的偏置（度）
  const char* topic_name,           // 反馈 topic 名
  const char* torque_topic_name,    // 力矩命令 topic 名
  uint32_t command_timeout_ms       // 命令超时（ms），必须大于 0
);
```

ID 越界、超时为 0、减速比非
有限或非正都会在构造时 `REQUIRE` 失败——这些是配置错误，不是运行期状态。

### 控制接口

```cpp
// 原始电流命令，超出 ±max_command 直接拒绝并计入无效命令
LibXR::ErrorCode SetRawCommand(int16_t command);

// 输出轴力矩（Nm）。非有限值返回 ARG_ERR；超出量程按量程饱和后照常下发
LibXR::ErrorCode SetTorque(float torque_nm);
```

两者的越界处理刻意不同：`SetTorque` 收到的是物理请求，要不到的力矩给到最大即可，
整帧停发反而更危险；`SetRawCommand` 收到的是寄存器级数值，越界只可能是调用方算错了。

### 诊断接口

```cpp
uint16_t GetMotorId() const;
uint16_t GetFeedbackId() const;
uint32_t GetInvalidCommandCount() const;   // 被拒绝的命令数
uint32_t GetInvalidFrameCount() const;     // 长度不足的反馈帧数
bool IsFeedbackReceived() const;
static const ModelSpec& GetModelSpec(MotorType type);
```

`OnMonitor()` 只在计数变化时上报一次，反馈超时与恢复同样各报一次，不会每周期刷屏。

### 反馈结构

```cpp
struct SolvedFeedback {
  float position_rad;           // 输出轴位置（rad），编码器绝对展开角度 / 总减速比 + init_pos_degree 偏置
  float velocity_rad_per_sec;   // 输出轴角速度（rad/s）
  float torque_nm;              // 输出轴力矩（Nm）
  uint8_t temperature_c;        // 温度（°C）
  bool temperature_valid;       // M2006 无温度反馈，此位为 false
};
```

## 反馈解码

反馈帧固定 8 字节、大端：位置 `[0,1]`（0-8191）、转速 `[2,3]`（RPM，有符号）、
实际电流 `[4,5]`（有符号）、温度 `[6]`。长度不足 8 的帧被丢弃并计入
`GetInvalidFrameCount()`；更长的帧只取前 8 字节。

单圈位置在模块内展开成连续角度：相邻两帧跳变超过半圈即判为一次回绕。位置与速度都除
以 `actual_total_ratio` 换算到输出轴。

力矩换算为 `raw * current_scale * torque_constant * (actual_total_ratio / stock_ratio)`：
型号表里的扭矩常数给在自带减速箱的输出端，所以只有外加的那一级减速比需要额外折算。

## 电机型号参数

| 型号 | 自带减速比 | 扭矩常数 | 电流量程 | 最大命令 | 反馈 ID | 控制帧 ID |
|------|-----------|----------|----------|----------|---------|-----------|
| GM6020 | 1:1 | 0.741 Nm/A | 3 A | ±16384 | 0x205-0x20B | 0x1FE / 0x2FE |
| M3508 | 3591:187 | 0.3 Nm/A | 20 A | ±16384 | 0x201-0x208 | 0x200 / 0x1FF |
| M2006 | 36:1 | 0.18 Nm/A | 10 A | ±10000 | 0x201-0x208 | 0x200 / 0x1FF |

反馈 ID = 型号的 `receive_id_base` + 电机 ID。

## 帧共享机制

- **ID 1-4** 共享第一个控制帧（GM6020: 0x1FE，M3508/M2006: 0x200）
- **ID 5-8** 共享第二个控制帧（GM6020: 0x2FE，M3508/M2006: 0x1FF）
- 槽位偏移 = `((id - 1) % 4) * 2` 字节
- 帧内任一电机命令过期，整帧本周期停发
- 无论挂了几台电机，整帧都以 8 字节发出，未占用的槽位为 0（零电流）

因此同一控制帧上的电机应配置相同的 `command_timeout_ms`，否则最短的那个决定整帧的
存活时间。

## 故障排查

**`DJIMotor[n]: feedback never received` / `feedback timeout`**
反馈超过 500ms 没来。检查 CAN 连接、电机是否上电、ID 是否冲突、反馈 ID 是否与配置一致。

**`DJIMotor[n]: rejected commands=x, malformed frames=y`**
`rejected commands` 增长说明有调用方给了越界或非有限的命令值；`malformed frames`
增长说明总线上有长度不足 8 字节的帧落到了这个反馈 ID 上。

**命令写入返回 `OUT_OF_RANGE`**
`SetRawCommand` 的入参超过了型号的 `max_command`。需要按物理量下发时用 `SetTorque`。

**整帧不发**
共享同一控制帧的某个电机没有在超时窗口内写过命令。确认每个电机都在被周期性驱动。

## 宿主测试

`tests/` 下是一套不依赖硬件的 GoogleTest 用例，覆盖 `TxSpec` 计算、命令编码与量程、
反馈解码与圈数展开、坏帧统计。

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
DJI 命令是 2 字节大端有符号数，反馈含 8 字节字段及保留字节，均为普通固定类型。

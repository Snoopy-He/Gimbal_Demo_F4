# Gimbal Demo F4

STM32F407 双轴云台 + 发射机构工程，使用 STM32 HAL、FreeRTOS、LibXR 6.0.1 和 XRobot 1.0.1 模块。

## 硬件与接线

- MCU：STM32F407IGH6，HAL + FreeRTOS（CMSIS-RTOS v2），`TIM14` 作为 LibXR 时间基准。
- `can1`：`yaw`（达妙 DM4310，ID 6，反馈 0x62，MIT 模式）、`pitch`（DM4310，ID 5，反馈 0x63，MIT 模式）、`fric_l`（大疆 M3508，ID 2）、`fric_r`（M3508，ID 1）、`ramm`（大疆 M2006，ID 4）。`CanManager` 以 1 ms 周期收发。
- `spi1` + `EXTI4`/`EXTI9_5`：BMI088；`TIM10_CH1` PWM 用于陀螺仪加热；`usart3`：DT7 遥控接收；`usart6`：`LibXR::STDIO` 串口日志。
- 上电后串口先输出 `OK`，随后每 50 ms 输出一行 `PITCH Nm cmd=... fb=...`（可在 `gimbal_task.cpp` 中切换/开启其他打印）。

## 目录结构

```
Core/                    STM32CubeMX 生成的外设与启动代码
Drivers/                 STM32 HAL 与 CMSIS
Middlewares/Third_Party/ LibXR（子模块）、FreeRTOS、LibHT
Modules/scu-hotpot/      随仓库提供的 6 个 XRobot 模块源码快照：
                         BMI088、CanManager、DJIMotor、DMMotor、RemoteControl、VQFModule
User/
  app_main.cpp           平台初始化、外设注册、启动任务
  xrobot.yaml            模块及参数配置（topic 名、PID、限位等）
  xrobot_main.hpp        由 xrobot.yaml 生成的入口（不要手改）
  libxr_config.yaml      LibXR 配置
  target/                业务代码（见下）
tools/generate_xrobot.py 基于本地模块快照重新生成 xrobot_main.hpp
cmake/、CMakeLists.txt、CMakePresets.json  构建配置
stm32_st_board.cfg       OpenOCD 调试板卡配置
```

`User/target/` 内的业务分层：

| 目录 | 职责 |
| --- | --- |
| `task/gimbal_task/` | 云台任务：初始化等待（2 s + topic 就绪）、1 kHz 调用 `Gimbal_Loop`、周期打印 |
| `task/shoot_task/` | 发射任务：初始化等待、1 kHz 调用 `Shoot_Loop`、周期打印 |
| `gimbal/` | 云台总装：遥控 + IMU → 目标输入 → `Axis_Loop`；离线/电机故障安全保护；pitch 重力前馈 |
| `axis/` | 单轴抽象：目标角积分、限位状态机、外部 IMU 角度注入、保护清力矩 |
| `motor/` | 统一电机封装：DJI/DM 驱动 topic 绑定、位置/速度串级 PID、故障检测与限幅 |
| `pid/` | 位置环、速度环、串级 PID |
| `imu/` | 订阅 `vqf_output`，取四元数解算欧拉角 |
| `remote/` | 订阅遥控 topic（DT7/ET08A 解码器），通道归一化、超时清零 |
| `fric/` | 摩擦轮：两路速度环，目标斜坡、起转/达速状态检测、故障锁存 |
| `ramm/` | 拨弹盘：位置式单格拨弹、连续发射间隔门控、堵转/清卡状态机（当前未启用） |
| `shoot/` | 发射总装：遥控映射、摩擦轮与拨弹盘联动、掉线关断 |

## 数据流

底层驱动与上层之间用 LibXR Topic 解耦；`Motor_C` 之上（`Axis`/`Gimbal`/`Shoot`）全部为同任务内的直接函数传参。

```
CAN 帧
  ↕  CanManager（1 ms 周期）
DMMotor / DJIMotor 模块（xrobot_main.hpp 创建）
  │  发布 fb topic                 ▲ 订阅 cmd topic（Topic::Callback）
  ▼                                │
Motor_C（motor/）
  │  GetFeedback() / Motor_Loop    ▲  Publish
  ▼                                │
Axis_C、Gimbal、Shoot（同任务 1 kHz 直接调用）
```

当前 topic（见 `User/xrobot.yaml`）：

| 模块 | 反馈 topic（payload） | 命令 topic（payload） |
| --- | --- | --- |
| yaw | `/yaw/fb`（`DMMotor::SolvedFeedback`） | `/yaw/cmd`（`DMMotor::ControlCommand`） |
| pitch | `/pitch/fb`（`DMMotor::SolvedFeedback`） | `/pitch/cmd`（`DMMotor::ControlCommand`） |
| fric_l | `/fric_l/fb`（`DJIMotor::SolvedFeedback`） | `/fric_l/torque_cmd`（`float`，N·m） |
| fric_r | `/fric_r/fb`（`DJIMotor::SolvedFeedback`） | `/fric_r/torque_cmd`（`float`，N·m） |
| ramm | `/ramm/fb`（`DJIMotor::SolvedFeedback`） | `/ramm/torque_cmd`（`float`，N·m） |
| IMU 链路 | `bmi088_gyro` / `bmi088_accl` → `vqf_output` | — |
| 遥控 | `/remote` | — |

`Motor_C` 在构造时通过 `BindTopics()` 创建命令 topic、并用 `SPSCQueue + QueuedSubscriber` 订阅反馈 topic；收到的反馈在 `RefreshFeedback()` 中排空队列取最新帧。`Axis`/`Gimbal`/`Shoot` 之间直接传参（如 `Axis_Loop(normalized_input, now_ms, &imu_data)`），避免在 1 kHz 控制链路上增加队列与延迟。

## 控制逻辑概述

- **遥控**：DT7 经 `usart3` 解码发布 `/remote`，`Remote_C::Update()` 排空队列取最新帧，通道归一化到 [-1, 1]（死区 5 / 量程 660），超过 200 ms 无帧则清零并视为离线。`Gimbal` 与 `Shoot` 各自持有订阅者。
- **云台俯仰/偏航**：`Axis_Loop` 用摇杆输入积分目标角 `Δtarget = input × Max_Target_Speed_ × dt × Control_Sensity × Remote_Polarity`（默认 `Max_Target_Speed_=0.5`、`Control_Sensity=0.02`，满幅 10 rad/s），再限幅后进入 `Motor_Loop`。角度闭环取自 IMU 欧拉角（`angle_source = IMU`），电机内部位置反馈仍可用于限位。yaw 限位设为 ±π（连续无限位）；pitch 限位状态机以编码器角为判据（`Min=-0.26`、`Max=0.44`，回差 0.02 rad，`kEncSign=-1`），只在限位侧限制目标增量。pitch 每拍叠加 `1.5 × cos(pitch)` 的重力前馈。
- **安全保护**：`Gimbal_SafetyCheck` 在未初始化、遥控离线、目标超时（100 ms）或任一轴 `IsReady()` 为假时调用 `Axis_C::SetProtect(true)`；保护状态下每拍清转矩（`Motor_C::Clear`）并把目标重锚到当前 IMU 角。`Motor_C` 检测反馈超时（默认 100 ms）与过温（默认 80 °C），故障或未使能时输出 0 转矩并复位 PID。
- **发射**：`shoot::Shoot` 1 kHz 循环。遥控 `S1` 拨到 `UP` 时调用 `Fric_.ON()`（目标 620 rad/s，斜坡 600 rad/s²，约 1 s 到速），否则 `Close()`；`Fric_C::DetectState()` 在两轮实测转速达到斜坡目标 90% 时返回 `ON`。`Fric` 达速且扳机通道 `ch[3] > 0.7` 时 `Ramm_.Fire()`，否则 `Ceasefire()`。`Ramm_C` 处于 `ON` 时按发射间隔把目标角自增一格（`Rad_Per_Ball_ = 25.1327 rad`，对应 9 槽机构一格），`Idle` 时保持 300 ms 后清零力矩。发射频率在 `Shoot_Init` 中设为 15 Hz（间隔约 67 ms，且不低于 `Rad_Per_Ball_ / Max_Speed_` 的物理下限）。

## 当前状态

- 已完成（实车验证过）：达妙 MIT/一拖四、大疆 M3508/M2006 闭环、电机反馈/故障/保护、云台遥控 + IMU 闭环、遥控离线零力矩保护、摩擦轮斜坡与发射链路。
- 待验证：pitch 编码器状态机限位（最近一次提交标记为“待测”，接入前先确认 `kEncSign` 方向与编码器/IMU 增量为 1:1）。
- 已知未完成/遗留：拨弹盘的堵转检测与反转清卡（`IsJammed`/`StartUnjam`/`StartShot` 与 `Shot_Tolerance_` 未在主流程中启用，`ON` 状态只按时间自增）；`Shoot::armed_`、`Ready_To_Fire`、`Shoot::Input` 当前未被使用；`Ramm_C::Fire()/Ceasefire()` 会覆盖 `Shoot_Init` 设定的发射频率（`Ceasefire` 的 0 Hz 会被夹到 1 Hz）；`Shoot::GetTargets()` 在摩擦轮未达速时不调用 `Ramm_.Ceasefire()`；`Mode_` 单发/连发模式未接入。

## 获取完整源码

```powershell
git clone --recurse-submodules https://github.com/Snoopy-He/Gimbal_Demo_F4.git
cd Gimbal_Demo_F4
```

已有仓库更新后执行：

```powershell
git pull --ff-only
git submodule update --init --recursive
```

`Middlewares/Third_Party/LibXR` 是固定版本的公开子模块，必须初始化。六个
`Modules/scu-hotpot/` 模块以源码快照随本仓库提供，包括本工程对 BMI088
头文件引用的修改；来源版本记录在 `xrobot.lock`。编译无需访问阿里云模块仓库。
`Modules/CMakeLists.txt` 和 `User/xrobot_main.hpp` 也随仓库提供。

### 在两台电脑上核对 Git 版本

在各自的仓库根目录执行以下只读命令。

```powershell
git rev-parse HEAD
git submodule status --recursive
git status --short --ignore-submodules=none
```

先比较两台电脑的主仓库提交号。提交号相同时，再看子模块状态行的首字符。
空格表示版本与主仓库记录一致，减号表示尚未初始化，加号表示检出的版本不同，
字母 U 表示合并冲突。最后一条命令用于检查本地改动，也会列出未跟踪且未被忽略的文件。

## 构建

安装 CMake（3.22 或更新版本）、Ninja 和支持 C++23 的 Arm GNU Toolchain，
并将 `cmake`、`ninja`、`arm-none-eabi-gcc`、`arm-none-eabi-g++` 加入 PATH。
本工程验证工具链为 STM32Cube 的 GNU Tools for STM32 15.3.1+st.1。
这些工具需要在新电脑上安装，不能用另一台电脑的 `build/` 缓存替代。

在仓库根目录执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug -j 8
```

产物位于 `build/Debug/Gimbal_Demo.elf`、`.hex`、`.bin`。`CMakePresets.json` 中另有 `Release` 预设，用法相同。

首次完整检出后的构建不需要安装 XRobot CLI，也不需要重新生成 CubeMX 代码。

已有工作目录报 `xrobot_main.hpp is stale`，或修改了 YAML、模块接口、硬件注册后，
在仓库根目录用项目的生成脚本读取随仓库提供的模块源码，再构建：

```powershell
python tools/generate_xrobot.py
cmake --preset Debug
cmake --build --preset Debug -j 8
```

脚本使用 XRobot 1.0.1 的生成器并将参与摘要计算的文本输入统一为 LF，保留本地内容修改。
支持当前 Python 环境或 pipx 安装的 XRobot。缺少生成器时，用 Python 3.10 或更新版本执行
`python -m pip install xrobot==1.0.1`。原生 `xrobot gen` 和 `xrobot setup` 要求模块为独立的 Git 检出。
本仓库以普通文件跟踪模块，请保留这些目录并使用上述脚本。

VS Code 配置使用 STM32Cube 扩展的 `cube-cmake` 命令；未安装该扩展时，
可直接在终端使用上述标准 CMake 命令构建。

## 调试与烧录

- `.vscode/launch.json` 提供 STM32Cube 扩展的 OpenOCD 调试配置（`stgdbtarget`），以及 cortex-debug 的 OpenOCD/J-Link 示例配置。
- `stm32_st_board.cfg` 当前使用 `interface/cmsis-dap.cfg`（SWD，`transport select swd`）；使用 J-Link 时改为 `interface/jlink.cfg`，Windows 下需为 J-Link 安装 WinUSB 驱动。
- 业务日志通过 `LibXR::STDIO` 输出到 `usart6`；各任务文件中的打印函数默认大多注释，按需打开。

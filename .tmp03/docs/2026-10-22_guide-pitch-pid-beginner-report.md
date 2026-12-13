# Pitch 调参操作清单

你负责改参数、遥控操作、用 Ember 导出 CSV；我负责分析数据，给下一轮改动。全程不需要 RTT 指令。

**2026-10-23 已将 RM/INFANTRY01 配置为无力矩补偿的单轴速度环起调。现在只做第 1～4 步，把第一份新 CSV 发我，不急着拟合或扫频。** 已编译不等于已烧录；桌面另一份 INFANTRY01 旧工程不改。

## 1. 设置第一轮参数并打开速度模式

本轮已按下面配置准备好。后续你自己调参，只修改 `User/config/pitch_config.hpp` 的已有定义，不要重复粘贴：

```cpp
// 打开 pitch 单轴整定，直接进入速度模式。
inline constexpr bool kEnableManualTuning = true;
inline constexpr ManualControl kManualControl = ManualControl::Speed;

// 满杆仅 3°/s，起步和松杆都缓慢变化。
inline constexpr float kManualMaximumSpeedDps = 3.0f;
inline constexpr float kManualAccelerationDps2 = 6.0f;

// 第一轮候选：只用速度 P，暂不加 I、D。
inline constexpr float kPitchSpeedKp = 1.50f;
inline constexpr float kPitchSpeedKi = 0.0f;
inline constexpr float kPitchSpeedKd = 0.0f;
inline constexpr float kPitchSpeedIntegralNm = 0.30f;
inline constexpr float kPitchOutLimitNm = 1.60f;
```

这些是短时试探值，不是已经调好的参数。零点、软限位和滤波不改；位置环参数此时不用调。

**当前重力模型关闭，系数全为 0，单轴整定路径还直接将力矩前馈置 0。** 不叠加重力、摩擦、外力或加速度力矩补偿；IMU 重力方向估计保留，不属于电机力矩补偿。无补偿、零 I 不保证托住枪管，先短时验证；若居中就下滑，立即停机并发 CSV，不直接执行长时间往返。未来要加入实测负载补偿，须明确修改整定路径，不能只填写旧模型系数。

1. 清空弹丸，两上方拨杆均置中档，确保枪管在安全中间位置、线束不受拉扯。
2. VS Code 执行 `Build Debug`，成功后用 Ember 烧录 `build/Debug/INFANTRY01.elf`。
3. 烧录后让程序运行；Ember 变量文件也选同一个 Debug ELF。
4. 不启动独立 RTT Server 或 Ozone，避免和 Ember 抢探针。

此配置下 yaw、视觉控制和发射被隔离，只调 pitch。速度模式松杆是零目标速度，**不保证固定角度保持**；补偿不足时可能下滑。持续抖动、明显下滑、受阻或输出顶限不动，立即右上回中停机，不继续加参数。停机后也要防止机构因重力下落。

## 2. Ember 添加这些数据

添加 **`g_pitch_pid_debug` 整组**，不要展开 `g_axis`。采样先用 50～100 Hz；导出 CSV 时保留整组全部字段，方便我判断数据是否有效。

界面重点看三张图：

| 图 | 放进去的字段 | 看什么 |
| --- | --- | --- |
| 速度 | `target_speed_dps`、`speed_dps`、`raw_speed_dps` | 目标与实际速度是否跟上、有无抖动 |
| 力矩 | `output_nm`、`feedback_torque_nm`、`feedforward_nm`、`integral_nm` | 输出、反馈、补偿和积分各是多少 |
| 角度 | `feedback_deg` | 当前角度，防止走到边界 |

整组里的 `mode`、`online`、`manual_tuning`、时间戳、序号、限幅标志和实际增益也都保留在 CSV，不能只导出图上这几条曲线。

看不到新组时：停止采样 → 重新选择本次 Debug ELF → 刷新变量 → 添加新组。旧 `g_temp_debug`、`g_pitch_test_debug` 不再使用。

## 3. 遥控怎么启动、怎么测试

**左上拨杆始终中档；右上拨杆上档使能，回中档停机。右摇杆上下控制 pitch 速度。** 不需要输入启动命令。[E1]

第一轮按下面做，保持在约 −10°～+8°中间区，不碰限位：

1. 两拨杆中档，开始采样，记录 3 秒。
2. 确认 `manual_tuning=1`、`online=1`、`mode=0`、`output_nm=0`、`feedforward_nm=0`，速度增益为 `1.5/0/0`。
3. 右摇杆居中，将右上拨到上档。确认 `mode=1`、`feedforward_nm=0`，先观察约 1 秒。
4. 若已经持续抖或明显下滑，立即停机，直接导出这一段发我，不往下测。
5. 若可控，右摇杆向一个方向打满约 1 秒，松杆，等约 2 秒。
6. 反方向同样打满约 1 秒，松杆，等约 2 秒。
7. 右上回中，继续记录约 2 秒，再停止采样、导出 CSV。

第一次先看角度数值确认正反方向，不凭“上拨/下拨”猜角度正负。靠近中间测试区边缘就提前松杆，别机械地等满秒数。

正常应看到：停机 `mode=0`，使能速度模式 `mode=1`；满杆最终目标约 ±3°/s。目标约需 0.5 秒爬到满速，这段不是全部由 PID 延迟造成。

使能后仍是 `mode=0`：先停机，检查拨杆、`online`、角度是否在原软限位内，以及是否烧对配置。若有停止锁存，排除故障后，两拨杆中档再重新上电，不通过乱改参数绕过。

原始速度可能在 0 和约 6°/s 的档位间跳，这是当前 CAN 测速的量化特点；不要一看到跳变就加 D。速度模式下不用拿 `target_deg-feedback_deg` 评价位置跟随。[E2]

## 4. 第一份 CSV 怎么发我

发以下三项即可：

1. Ember 导出的原始完整 CSV。
2. 本轮 `pitch_config.hpp` 文件。
3. 一句话说明感受，例如“使能就抖”“不抖但跟得慢”“松杆后下滑”；注明有无手扶、碰撞或卡线。

文件名可用 `pitch_R01_speed.csv`。我会先检查数据和输出，再告诉你下一轮只改哪个数。

你自己粗调时，每轮重新编译烧录，重复第 3 步的相同动作：

| 这一轮现象 | 下一轮操作 |
| --- | --- |
| 可控、不抖、未饱和，但速度跟随偏慢 | 下一轮只把 P 增加约 10%～20%，例如 `1.50 → 1.65`，其余不变 |
| 加 P 后开始持续抖 | 停机，退回上一轮稳定值，发 CSV |
| 输出长期顶限，但电机不动/托不住 | 停机发 CSV，先查承重、补偿和机械问题，不继续加 P/I |
| P 已稳定，但持续速度偏差明显 | 发 CSV；确认后可从小 I 候选如 `0.10` 开始，其他不变 |

第一轮 D 保持 0。每轮只改一项，别同时改 P、I、滤波和输出上限。

## 5. 能稳定慢速运行后，再采综合负载补偿

等我确认速度粗调数据可用，再做这一阶段：

1. 保持速度模式和已稳定的参数；补偿继续关闭，不预先填系数。
2. 满杆仍先用 3°/s，在约 −18°～+10°之间慢速往返；这是测试范围，**不改原软限位**。
3. 每份 CSV 都包含同一区间的正向和反向运动。到测试端点前松杆、减速，再换向，不撞挡块。
4. 不改参数、载荷和线束，独立重复至少三次，每次导出一份完整 CSV。
5. 三份一起发我。我筛除起步、刹车、受阻和饱和段，用角度、方向、速度及反馈力矩拟合综合负载，再对照 `output_nm`。

如果 3°/s 一顿一顿，先发数据，不强行拟合；再决定是否试 6°/s或改善测速。不要用手扶着采，不要只采单方向，也不要只采积分项。

先按正反方向分别分析，保留摩擦/线束阻力的方向差异。我给你拟合结果和填写方案后，你再修改配置、编译烧录并验证，不需要先学 MATLAB。现有 `fit_pitch_gravity.m` 会取双向均值，不能直接当作完整的综合负载补偿结果；这一阶段先发 CSV，不自行套用它的系数。

## 6. 补偿后继续调速度环，再调位置环

本轮不启用任何外力补偿；以下是以后的阶段安排，拿到新 CSV、确认方案后再执行。积分项属于 PID 反馈，不是额外外力前馈。

1. 速度环继续先微调 P，每次约 10%～20%，重复相同短时动作。
2. P 稳定但制动后有摆动时，把 CSV 发我，再决定是否加少量 D；不需要 D 就保持 0。
3. 持续速度偏差再调 I。若出现松杆后反复慢摆，先停机，不继续增大 I。
4. 速度环确认后，停机，将配置改为位置模式：

```cpp
inline constexpr bool kEnableManualTuning = true;
inline constexpr ManualControl kManualControl = ManualControl::Position;
```

5. 位置环先设 `kPitchPositionKp=2.0f`、`kPitchPositionKi=0.0f`、`kPitchPositionKd=0.0f`；内环及补偿保持已验收值，重新编译烧录。
6. 仍用左上中档、右上上档，右摇杆短拨，让目标移动约 2°～3°，松杆保持 3 秒，再反向；导出 CSV。
7. 这次重点画 `target_deg` 与 `feedback_deg`。我分析后再给下一轮位置 P；暂不加外环 I/D。

基础运动稳定后才做扫频。当前代码没有自动扫频入口，不输入旧 `pitchtest sine`，到那一步再按实际行程和采样率增加激励。

## 7. 调完后恢复正常控制

停机，将 `kEnableManualTuning=false`，保存已验收增益，重新编译烧录。正常遥控速度比单轴测试高，先轻拨、小行程验收，不立刻打满杆。

本轮只调速度/位置环，不另调 GM6020 内置电流环，也不改变电流模式、零点或软限位。

---

操作依据：E1：[任务使能与模式](../User/task/gimbal_task.cpp)；E2：[观测字段](../User/driver/debug.hpp)与 [DJIMotor 换算](../Modules/DJIMotor/DJIMotor.cpp)；[参数文件](../User/config/pitch_config.hpp)。起调值仅为待实车验证的候选。

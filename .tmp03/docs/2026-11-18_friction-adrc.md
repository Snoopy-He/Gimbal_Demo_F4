# 摩擦轮 ADRC 驱动与 2500 rpm/s 斜坡（2026-11-18）

对象：`shot` 线程的两台 M3508 摩擦轮。拨弹轮（M2006 / 旧 EISMC）本次未改。

## 1. 一句话

摩擦轮目标斜坡由 **1500 rpm/s（3 rpm/2 ms）提高到 2500 rpm/s（按 dt 计算）**；新增专门的
**一阶线性 ADRC（LADRC）** 转速驱动，由 **天地飞 CH5 上档（W.BUS 原始约 353，归一化约 −100）**
选用，拨到其他档位、遥控掉线或 ADRC 参数非法时自动切回原来的 PD。

## 2. 改动文件

| 文件 | 改动 |
|---|---|
| `User/driver/adrc.hpp` | **新增**：LADRC 专用驱动（跟踪微分器 + 线性扩张状态观测器 + 误差反馈 + 参考加速度前馈）。纯标量数学，不依赖 HAL。 |
| `User/config/adrc_config.hpp` | **新增**：ωc、ωo、b0、目标变化率、前馈系数、输出限幅。 |
| `User/config/friction_config.hpp` | `kFricRampRpmPerCycle` → `kFricRampRpmPerSec = 2500.0f`，斜坡改按 dt 积分。 |
| `User/config/remote_config.hpp` | 新增 `kEt08aAdrcChannel = 5`，并用 `static_assert` 排除与摇杆/开火/视觉/使能通道冲突。 |
| `User/driver/rc.hpp` | 新增 `kEt08aAdrcSwitch`（默认上档）与 `drv::AdrcSelected()`：必须遥控在线且 CH5 停在该档。 |
| `User/task/shot_task.hpp/.cpp` | 摩擦轮速度环改为 `FrictionRaw()`：ADRC 档走 `motor.adrc`，其余走原 PD；切换时播种观测器、清微分滤波；原始转速单独保存给 ADRC；观测增加 ADRC 字段。 |

## 3. 斜坡

```
friction_target_rpm_ = spin ? min(5800, friction_target_rpm_ + 2500 * dt) : 0
```

- 5800 rpm 用时 2.32 s（原 3.87 s），到 4000 rpm 就绪下限约 1.6 s。
- 按 dt 积分，不再依赖“每周期 3 rpm”，改控制周期不需要重算常数。
- 停火仍是“目标立刻置 0 + 零速主动减速”，只有升速走斜坡。

## 4. ADRC 结构（`drv::AdrcSpeed`）

一阶对象 `y' = -a·y + b0·u + d(t)`，其中 `y`、`u` 分别是 rpm 与原始电流计数：

1. **跟踪微分器**：限制目标变化率（默认 6000 rpm/s，大于 2500 斜坡），输出平滑参考 `r` 和 `ṙ`。
2. **线性 ESO**：`β1 = 2ωo`、`β2 = ωo²`，`z1` 观测转速、`z2` 观测总扰动（摩擦、负载、b0 偏差）。
3. **误差反馈 + 扰动补偿**：`u0 = ωc·(r − z1) + ṙ`，`u = (u0 − z2)/b0`，再按 `kOutputLimitRaw` 限幅；
   限幅后的 `u` 回写给 ESO，天然不会积分饱和。

**切换不跳变**：切到 ADRC 时用 `Reset(当前转速, 上一拍原始电流)` 播种，稳态关系
`0 = z2 + b0·u` 保证首拍输出与 PD 的上一拍基本一致；切回 PD 时把微分滤波状态对齐当前转速。

**失效回退**：`adrc_active_` 只在「使能、两轮在线、温度正常、遥控在线且 CH5 在上档」同时满足时为真。
任一条件丢失都立即回 PD 或输出 0，观测器状态清零。

## 5. 参数与默认值

| 参数 | 默认 | 说明 |
|---|---|---|
| `kSpeedBandwidth` ωc | 30 rad/s | 闭环带宽，约 25 ms 时间常数；等效比例增益 ωc/b0 ≈ 30 raw/rpm。 |
| `kObserverBandwidth` ωo | 150 rad/s | 取 5ωc；500 Hz 下 `ωo·dt = 0.3`，一阶欧拉离散稳定。 |
| `kInputGain` b0 | 1.0 (rpm/s)/raw | 按满量程 16384 计数≈0.31 Nm、折算惯量约 2e-4 kg·m² 估算。 |
| `kTargetRateRpmPerSec` | 6000 rpm/s | 大于 2500 斜坡，正常时不起限速作用，只防目标突变。 |
| `kReferenceFeedForward` | 1.0 | 按目标变化率前馈，斜坡阶段显著减小滞后；可设 0 对比。 |
| `kOutputLimitRaw` | 12000 | 约 14.6 A；16384 为 20 A。 |

**整定顺序**：先 `kReferenceFeedForward = 0`、ωc 取 15～20 看是否稳定；再逐步加 ωc 到
转速阶跃有一点点过冲；ωo 保持 3～8 倍 ωc；最后打开前馈。b0 只影响增益标度，实测转速上升比
预期快就把 b0 调大，慢就调小。

## 6. CH5 映射与核对

- 天地飞 W.BUS 原始值范围约 353～1694，中点 1024；`CH_UP_VALUE = 353`、`CH_DOWN_VALUE = 1694`。
  归一化 −100 即 **原始 353 = 上档**，所以 ADRC 档位常量取 `kSwUp`。
- 想改成下档只需把 `drv::kEt08aAdrcSwitch` 改成 `kSwDown`（`rc.hpp` 一行）。
- 上电前先核对：`et08a.ch5`（调试器看 `Et08aObservation`）在 ADRC 档应约为 **353**；
  `shoot.adrc_switch_raw` 同步显示该原始值，`shoot.adrc_selected` 为 1 才说明映射正确。
- 通道冲突由 `remote_config.hpp` 的 `static_assert` 在编译期拦截（已被摇杆 CH1～CH4、
  开火 CH2、视觉 CH6、开火模式 CH7、使能 CH8 占用）。

## 7. 新增观测字段（`shoot`）

| 字段 | 含义 |
|---|---|
| `friction_mode` | 1 = 本周期摩擦轮走 ADRC，0 = 原 PD。 |
| `adrc_selected` | 1 = CH5 停在上档并在线（不代表已运行，还要看 `friction_mode`）。 |
| `adrc_switch_raw` | CH5 的 W.BUS 原始值，用来核对 −100 档位。 |
| `friction_sync_speed` | 左右轮去方向后的转速差（左 − 右），rpm；直接衡量“速度一致性”。 |
| `friction_raw_left/right` | 本拍下发的原始电流计数。 |
| `adrc_z1_left/right` | ESO 观测转速，应紧贴 `left_speed/right_speed`。 |
| `adrc_z2_left/right` | ESO 观测总扰动，rpm/s；稳态约为摩擦与负载的相反数。 |

## 8. 数值校核（离线，非实车）

按 `adrc.hpp` 的同一套离散方程、2 ms 周期、一阶对象 + 恒定摩擦 + 1 rpm 量化噪声：

| 工况 | 斜坡误差 | 稳态 | 峰值电流 | 负载冲击偏差 |
|---|---|---|---|---|
| b0 与实际一致 | 5.4 rpm | 5800.0 | 2896 raw | — |
| 实际 b0 = 2×（偏小） | 8.4 rpm | 5800.0 | 2688 raw | — |
| 实际 b0 = 0.5×（偏大） | 25 rpm | 5800.0 | 6361 raw | — |
| +2000 rpm/s 持续 20 ms | — | — | — | 19.8 rpm |

结论：±2 倍的 b0 偏差仍能稳定跟踪，负载冲击主要靠 `z2` 补偿；默认参数可直接上台架。

## 9. 上车验证顺序

1. **清空弹丸**，架空摩擦轮，保留物理断电；确认 `shoot.online_mask = 7`、`et08a.online = 1`。
2. CH5 放中/下档（`adrc_selected = 0`），CH7 上档起转：确认原 PD 行为与改动前一致（斜坡变快）。
3. CH5 拨上档：`adrc_selected = 1`、`friction_mode = 1`，观察 `friction_raw_*` 是否平滑接管；
   盯 `adrc_z1_*` 是否跟着反馈、`adrc_z2_*` 稳态是否基本恒定。
4. 中档停转：确认 `friction_mode` 回 0、两轮自由停车，无反向抽动。
5. 两轮都稳定在 5800 后，比较 `friction_sync_speed`：ADRC 档应明显小于 PD 档（这是“弹速一致”的直接指标）。
6. 最后才装弹、测弹速一致性；任何异响、持续抖动、电流顶到 12000 或温升异常立即断电回退。

## 10. 已知限制

- 本改动**只做了编译与离线数值验证，未烧录、未实机动作**。
- ADRC 只作用于摩擦轮；拨弹轮仍用原 EISMC，开火逻辑、就绪判断、堵转保护均未改。
- 就绪判断仍用低通转速与原阈值；`friction_sync_speed` 目前只观测，不拦截开火，
  避免某一轮存在固定偏差时永久无法开火。
- 温度、掉线、未使能时会 `Publish(0)` 并清 ADRC 状态；重新满足条件后重新播种。
- 若把 ωo 调大到 `ωo·dt` 接近 1，一阶欧拉离散会失真：升 ωo 时先确认没有高频抖动。

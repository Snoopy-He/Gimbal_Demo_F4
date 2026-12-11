# VQF 参数调节指南

本文面向已经完成单位、坐标系、采样时序和传感器标定的 VQF 集成。调参不能修复
错误单位、左手坐标系、重复旧样本、错误采样周期或未标定磁力计。

当前模块只允许在 `Filter::Create()` 时传入参数。参数变化后必须创建新实例并重新
收敛，不支持在运行中直接改写内部状态。

## 1. 调参前先确认数据正确

在修改默认值前，先检查：

- gyro 已转换为 rad/s；
- accel 已转换为 m/s²；
- gyro、accel、mag 已映射到同一右手坐标系；
- 磁力计已完成硬铁、软铁和量程标定；
- `SamplingPeriods` 填的是秒，而不是 Hz；
- 每次 `Update()` 对应一个真实新样本；
- 输入不存在 NaN、Inf、削顶或传输损坏；
- 静止时 accel 模长和 gyro 均值符合传感器规格。

如果 6D 姿态正常而 9D 航向异常，优先检查磁力计，不要先放宽磁扰阈值。

## 2. 建议记录的数据

一次可复现的调参实验至少记录：

- 原始时间戳和实际更新事件类型；
- 已换算、已轴映射的 gyro、accel、mag；
- `orientation_3d`、`orientation_6d`、`orientation_9d`；
- `heading_delta_radians`；
- `gyroscope_bias_rad_per_second`；
- `gyroscope_bias_uncertainty_rad_per_second`；
- `rest_detected`；
- `magnetic_disturbance_detected`；
- 参数全集、传感器 ODR/量程和固件版本；
- 可用时记录外部姿态真值或明确的静止/旋转事件标记。

bias 和 bias uncertainty 的公开单位为 rad/s。如需与参数中的 °/s 比较：

```text
deg/s = rad/s × 180 / π
```

不要只观察最终四元数；检测标志、bias 和 heading delta 更容易定位是哪一组参数导致
问题。

## 3. 推荐调节顺序

一次只调整一个参数组，并在相同数据集上与默认值回放比较：

1. 固定真实采样周期、单位、轴映射和传感器标定。
2. 调整倾角响应：`tauAcc`。
3. 调整静止检测：`restFilterTau`、`restMinT`、`restThGyr`、`restThAcc`、`biasClip`。
4. 调整 gyro bias：`biasSigmaInit`、`biasForgettingTime`、`biasSigmaMotion`、
   `biasVerticalForgettingFactor`、`biasSigmaRest`。
5. 调整正常磁航向响应：`tauMag`、`magCurrentTau`、`magRefTau`。
6. 调整磁扰检测和恢复：`magNormTh`、`magDipTh`、`magMinUndisturbedTime`。
7. 最后调整新磁场接受和长磁扰策略：`magNewTime`、`magNewFirstTime`、
   `magNewMinGyr`、`magMaxRejectionTime`、`magRejectionFactor`。

先调后级参数会掩盖前级问题。例如磁力计标定错误时增大 `magNormTh`，可能只是让
错误磁场更难被检测。

## 4. 主功能开关

| 参数 | 默认值 | 作用 | 关闭后的影响 |
|---|---:|---|---|
| `motionBiasEstEnabled` | `true` | 根据倾角修正在运动阶段估计 gyro bias | 运动中 bias 收敛能力下降，静止 bias 仍可工作 |
| `restBiasEstEnabled` | `true` | 静止检测并用静止 gyro 更新 bias | `rest_detected` 不会成立，失去高精度静止 bias 更新 |
| `magDistRejectionEnabled` | `true` | 检测并拒绝受扰磁场 | 9D 会直接使用磁场，附近电机、磁铁或大电流更容易造成航向跳变 |

建议产品默认全部启用。功能开关主要用于无磁应用、对照实验或明确知道代价的资源/
行为裁剪，不应当作为数据异常的临时绕过手段。

## 5. 倾角和正常航向参数

### 5.1 `tauAcc = 3.0 s`

`tauAcc` 是近似惯性系中 accel 二阶 Butterworth 低通的时间常数：

```text
fc = √2 / (2πτAcc)
```

| 调整方向 | 结果 |
|---|---|
| 减小 | 更快相信重力方向，倾角收敛更快，但线性加速度更容易污染姿态 |
| 增大 | 更依赖 gyro，动态加速度影响更小，但倾角收敛和 gyro 漂移修正更慢 |

优先观察 6D 姿态：

- 静止后俯仰/横滚恢复太慢：尝试减小；
- 加减速或冲击时倾角明显跟着运动偏移：尝试增大；
- 高频振动导致倾角噪声：先处理机械振动、采样和抗混叠，再考虑增大。

### 5.2 `tauMag = 9.0 s`

`tauMag` 控制正常磁场下 heading correction 的一阶时间常数：

```text
fc = 1 / (2πτMag)
```

| 调整方向 | 结果 |
|---|---|
| 减小 | 9D 航向更快跟随磁力计，但磁噪声和残余标定误差更明显 |
| 增大 | 航向更平滑、更依赖 gyro，但绝对航向收敛更慢 |

如果 6D 稳定而 9D 高频抖动，可适当增大；如果干净磁环境下航向恢复过慢，可适当
减小。磁扰引起的大跳变应优先处理磁标定和磁扰参数，而不是只增大 `tauMag`。

## 6. Gyro bias 参数

### 6.1 参数总览

| 参数 | 默认值 | 单位 | 减小时 | 增大时 |
|---|---:|---:|---|---|
| `biasSigmaInit` | 0.5 | °/s | 初始更相信零 bias，初期修正更保守 | 初始不确定度和初期 Kalman 增益更大 |
| `biasForgettingTime` | 100 | s | 过程噪声更大，bias 更快适应也更易波动 | bias 更稳定，但温漂或长期变化跟踪更慢 |
| `biasClip` | 2.0 | °/s | 更早裁剪 bias，真实 bias 超限时无法收敛且可能阻止静止检测 | 允许更大 bias，也更可能把恒定慢转误判为静止候选 |
| `biasSigmaMotion` | 0.1 | °/s | 更信任运动 bias 观测，收敛更快 | 运动 bias 更新更弱、更平滑 |
| `biasVerticalForgettingFactor` | 0.0001 | 无 | 不可观测竖直方向更慢衰减到零 | 人工零观测更强，竖直 bias 更快衰减到零 |
| `biasSigmaRest` | 0.03 | °/s | 更信任静止 gyro，静止 bias 收敛更快 | 静止更新更保守、更平滑 |

### 6.2 调节原则

`biasSigmaInit` 应覆盖上电时合理的 gyro bias 范围，但不是越大越好。设置过小会导致
初始 bias 修正迟缓；设置过大可能造成初期估计变化过强。

`biasForgettingTime` 决定协方差从 0 增长到 `(0.1 °/s)²` 的时间。温度变化明显且
bias 跟踪太慢时可减小；稳态 bias 抖动时可增大。

`biasClip` 同时参与 bias/观测误差裁剪和静止检测。实测静态 gyro 某轴 bias 接近或
超过该值时，不能仅增大 rest 阈值；应先检查单位、量程、校准和传感器健康，再决定
是否提高 `biasClip`。

`biasSigmaMotion` 和 `biasSigmaRest` 表示收敛后的目标不确定度。数值越小，算法对该
观测路径的信任越强。不要同时大幅减小两者，否则噪声或误静止更容易进入 bias。

运动阶段不使用磁力计估计 bias，因此竖直方向不可观测。`biasVerticalForgettingFactor`
控制一个把该方向逐步拉回零的人工观测：数值越大，回零越强。

## 7. 静止检测参数

| 参数 | 默认值 | 单位 | 作用 |
|---|---:|---:|---|
| `restMinT` | 1.5 | s | 连续满足条件多久后才报告静止 |
| `restFilterTau` | 0.5 | s | gyro/accel 静止参考低通时间常数 |
| `restThGyr` | 2.0 | °/s | gyro 与低通参考的偏差阈值 |
| `restThAcc` | 0.5 | m/s² | accel 与低通参考的偏差阈值 |
| `biasClip` | 2.0 | °/s | gyro 各分量绝对值还必须不超过此值 |

调整方向：

- `restMinT` 减小：更快进入静止，也更容易短暂误判；
- `restMinT` 增大：更稳健，但短暂停留可能来不及更新 bias；
- `restFilterTau` 减小：参考更快跟随输入，响应快，但平滑运动更可能看起来“稳定”；
- `restFilterTau` 增大：参考变化更慢，进入/退出判定更迟；
- `restThGyr`、`restThAcc` 增大：更容易判静止，误判风险升高；
- `restThGyr`、`restThAcc` 减小：更严格，噪声较大的硬件可能永远无法进入静止。

推荐数据段：

1. 完全静止 20～60 秒；
2. 缓慢匀速转动；
3. 轻微振动但无宏观运动；
4. 短暂停顿；
5. 平移加减速但姿态不变。

验收时既要检查“真正静止能进入”，也要检查“匀速转动和振动不会误进入”。

## 8. 磁场滤波、检测与拒绝参数

### 8.1 当前磁场与参考场

| 参数 | 默认值 | 单位 | 调整影响 |
|---|---:|---:|---|
| `magCurrentTau` | 0.05 | s | 当前 norm/dip 的快速低通；`-1` 表示禁用低通 |
| `magRefTau` | 20 | s | 已接受参考磁场缓慢跟随环境的时间常数 |
| `magNormTh` | 0.1 | 相对值 | norm 相对参考允许偏差，0.1 表示 10% |
| `magDipTh` | 10 | ° | dip angle 相对参考允许偏差 |
| `magMinUndisturbedTime` | 0.5 | s | 连续满足阈值多久后才清除受扰状态 |

`magCurrentTau`：

- 减小到接近零：检测响应更快，但噪声和不同步更容易造成抖动；
- 增大：norm/dip 更平滑，但干扰进入和退出都有延迟；
- 设为 `-1`：直接使用磁力计，只有在数据足够干净且同步明确时才建议评估。

`magRefTau` 越小，参考场越快跟随当前被认为正常的磁场，也越可能逐渐吸收缓慢变化的
环境误差；越大则参考更稳定，但跨环境后的适应更慢。

`magNormTh`、`magDipTh` 越小越敏感；越大越宽容。受扰标志频繁抖动时，先检查磁力计
噪声、同步和标定，再小幅增加阈值或 `magCurrentTau`。不能为了消除标志而无限放宽，
否则真实磁干扰会直接影响航向。

### 8.2 新磁场接受

| 参数 | 默认值 | 单位 | 作用 |
|---|---:|---:|---|
| `magNewTime` | 20 | s | 接受不同稳定磁场为新参考所需时间 |
| `magNewFirstTime` | 5 | s | 尚无参考场时首次接受所需时间 |
| `magNewMinGyr` | 20 | °/s | 新参考累计时间所需的最小角速度 |

只有 norm/dip 在候选范围内且运动量满足要求时，候选时间才会累计。

- 缩短 `magNewTime`：跨环境恢复更快，但更容易把持续干扰当作新正常场；
- 增大 `magNewTime`：更保守，长期处于新环境时恢复更慢；
- 缩短 `magNewFirstTime`：首次航向参考建立更快，初始错误参考风险增加；
- 减小 `magNewMinGyr`：低运动应用更容易建立参考，但可观测性更弱；
- 增大 `magNewMinGyr`：要求更充分旋转，低动态设备可能长期无法接受新参考。

如果产品启动后长期静止且 9D 航向迟迟不建立，应先确认是否有足够旋转，而不是直接
降低所有磁阈值。

### 8.3 短期和长期磁扰

| 参数 | 默认值 | 单位 | 作用 |
|---|---:|---:|---|
| `magMaxRejectionTime` | 60 | s | 完全禁止磁航向修正的最大累计时间 |
| `magRejectionFactor` | 2 | 倍数 | 超时后降低 heading correction 增益的倍数 |

受扰时间未超过 `magMaxRejectionTime` 时，航向只靠 gyro 推进。超过后，为避免永远
失去绝对航向，算法恢复低增益磁修正，近似把 `tauMag` 放大
`magRejectionFactor` 倍。

- 增大 `magMaxRejectionTime`：更长时间隔离磁干扰，但 gyro 航向漂移会累积更久；
- 减小 `magMaxRejectionTime`：更早恢复低增益磁修正，也更早受到持续磁畸变影响；
- 增大 `magRejectionFactor`：长期干扰下修正更慢、更保守；
- 减小 `magRejectionFactor`：长期干扰下修正更快，但更信任受扰磁场。

该 factor 还影响拒绝计时器在正常磁场中的恢复速度：factor 越大，正常场下计时器
回落越快。工程上建议从默认值附近调整；小于 1 的配置虽然可通过定义域检查，但会
改变“降权”的直观含义，必须单独做完整回归。

## 9. 现象到参数的排查表

| 现象 | 先排除 | 第一调节方向 |
|---|---|---|
| 静止后倾角恢复太慢 | 采样周期、accel 单位 | 减小 `tauAcc` |
| 平移加速时倾角明显偏移 | accel 量程/削顶、机械振动 | 增大 `tauAcc` |
| 干净环境下 9D 航向响应慢 | mag 标定、ODR、轴映射 | 减小 `tauMag` |
| 9D 航向高频抖动 | mag 噪声和同步 | 增大 `tauMag` 或 `magCurrentTau` |
| `rest_detected` 永远为 false | gyro 单位、bias、振动 | 增大 rest 阈值或减小 `restMinT`，每次只改一项 |
| 缓慢匀速转动被误判静止 | `biasClip` 是否过大 | 减小 `restThGyr`、`restThAcc` 或 `biasClip` |
| bias 收敛太慢 | 是否有静止/运动可观测段 | 减小对应 sigma 或 `biasForgettingTime` |
| bias 在稳态抖动 | 误静止、传感器噪声 | 增大对应 sigma 或 `biasForgettingTime` |
| 磁扰标志频繁跳变 | 标定、噪声、不同步 | 增大 `magCurrentTau`，再小幅调整 norm/dip 阈值 |
| 新环境中长期保持受扰 | 是否有足够旋转 | 减小 `magNewTime` 或 `magNewMinGyr` |
| 短时磁铁靠近导致航向跳变 | `magDistRejectionEnabled`、磁标定 | 减小 norm/dip 阈值或增大 `magMinUndisturbedTime` |
| 长期磁扰后航向被慢慢拉偏 | gyro 漂移是否可接受 | 增大 `magMaxRejectionTime` 或 `magRejectionFactor` |

表中方向只适用于数据契约正确后的局部调整，不能替代同一数据集上的 A/B 回归。

## 10. 建议实验矩阵

使用一段固定、可回放的数据，覆盖：

1. 上电静止 30 秒；
2. 绕三轴分别正向和反向旋转；
3. 保持姿态做平移加减速；
4. 干净磁环境下完成充分转动；
5. 短于 `magMaxRejectionTime` 的磁扰；
6. 长于 `magMaxRejectionTime` 的磁扰；
7. 移除磁扰并观察恢复；
8. 温度变化或长时间运行。

每组参数至少比较：

- 静止/动态倾角误差和收敛时间；
- 航向噪声、漂移和磁扰后的最大偏差；
- bias 收敛时间、稳态波动和温漂跟踪；
- rest/mag 标志的误报、漏报和进入/退出延迟；
- 所有输出是否始终有限、四元数是否归一化。

没有外部真值时，只能评估稳定性和一致性，不能据此声称绝对姿态精度。

## 11. 保守搜索方法

默认参数已经针对多类数据集做过统一评估，应先把默认值作为基线。第一轮可以使用
对数或倍数网格，而不是随意输入极端值：

```text
时间常数：0.5×、1×、2× 默认值
sigma：   0.5×、1×、2× 默认值
阈值：    0.7×、1×、1.5× 默认值
持续时间：0.5×、1×、2× 默认值
```

这只是工程搜索起点，不是推荐工作范围。每轮只调整一个参数组，保留基线结果和失败
数据。`Create()` 拒绝配置时，不要绕过校验；应缩小搜索范围或改用更合适的
`Scalar`，并重新检查参数组合。

## 12. 示例配置写法

下面只演示如何集中管理参数，不代表特定产品的推荐值：

```cpp
VQF::Params<float> MakeVqfParams() noexcept {
  VQF::Params<float> params{};

  // 倾角/航向：先保留上游默认值建立基线。
  params.tauAcc = 3.0F;
  params.tauMag = 9.0F;

  // 产品确认需要后，再根据固定回放数据逐项修改。
  params.motionBiasEstEnabled = true;
  params.restBiasEstEnabled = true;
  params.magDistRejectionEnabled = true;
  return params;
}
```

建议把最终参数、传感器型号/量程/ODR、实验数据版本和验收指标一起纳入版本管理，
不要只提交一组缺少来源的数字。

## 13. 调参验收清单

- 默认参数基线已经保存；
- 每次只修改一个参数组；
- 使用完全相同的输入事件序列回放；
- float MCU 配置使用 float 结果验证；
- 覆盖静止、运动、平移加速度、短/长磁扰和恢复；
- rest/mag 离散标志有明确的误报和漏报指标；
- bias 收敛速度与稳态噪声均满足要求；
- 3D、6D、9D 的用途和坐标系没有混淆；
- 极端配置能被 `Create()` 明确拒绝；
- host 回放、交叉编译和真实硬件实验分别记录，不互相替代。

## 参考

- [VQF 官方参数说明](https://vqf.readthedocs.io/en/latest/ref_cpp_params.html)
- [VQF 官方 FAQ](https://vqf.readthedocs.io/en/latest/faq.html)
- [本模块参数定义](../VQFParams.hpp)
- [接入指南](integration_guide_cn.md)

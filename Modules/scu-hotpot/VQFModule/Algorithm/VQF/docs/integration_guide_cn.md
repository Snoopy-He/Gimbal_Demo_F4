# VQF MCU 接入指南

本文说明如何把 `Algorithm/VQF` 接入 MCU 应用，并正确处理构建、采样时序、单位、
坐标系、输出和异常数据。本文对应本仓库固定的 VQF 2.1.1 派生实现，不描述
上游 batch/offline API。

## 1. 模块边界

本模块提供：

- 在线 3D gyro strapdown、6D gyro+accel 和 9D gyro+accel+mag 姿态；
- 运动和静止阶段的陀螺仪偏置估计；
- 静止检测、磁干扰检测和磁干扰拒绝；
- gyro、accel、mag 不同名义频率下的同步或异步更新；
- `float`、`double` 两种标量实例。

本模块不负责：

- 传感器寄存器、DMA、时间戳、丢样检测和数据同步；
- 原始量程换算、零偏/比例因子/温漂标定和磁力计软硬铁标定；
- PCB 安装方向到机体坐标系的轴映射；
- 线程同步、日志、I/O、动态采样周期或运行时参数修改；
- NED/NWU、Eigen、LibXR 等外部数学类型转换。

产品适配层必须先完成这些工作，再向 VQF 提交数据。

## 2. 构建接入

### 2.1 当前 xr_demo 工程

`Modules/VQF/Algorithm/VQF/CMakeLists.txt` 定义 header-only 目标 `VQF`，公开算法 include
目录和 `cxx_std_23`。根工程通过 `Algorithm/CMakeLists.txt` 注册该目标，再由
`XR_MODULE_DEPS` 将 `VQF` 传播到 `xr` 和最终固件目标。因此当前工程只需要：

```cpp
#include "VQF.hpp"
```

不要直接包含 `detail/VQFCore.hpp` 或 `detail/VQFCore.tpp`。

### 2.2 其他 CMake 工程

如果在不使用本工程模块扫描的目标中复用，可显式接入：

```cmake
add_subdirectory(path/to/Modules/VQF/Algorithm/VQF)
target_link_libraries(your_firmware PRIVATE VQF)
```

消费目标必须支持 C++23。模块自身不链接 HAL、RTOS、Eigen、线程或堆分配器。

## 3. 选择 `float` 还是 `double`

MCU 产品通常优先使用：

```cpp
using VqfScalar = float;
using VqfFilter = VQF::Filter<VqfScalar>;
```

`float` 可减少实例内存和标量运算成本；内部 Butterworth 系数和延迟状态仍使用
`double`，这是固定上游数值策略。只有目标具备合适的双精度性能、并且实际数据和
验证结果证明有收益时，才考虑 `Filter<double>`。

不要在同一条产品数据流中交替使用两种实例，也不要把 host `double` 结果直接当作
MCU `float` 的逐位参考。

## 4. 创建过滤器

三个采样周期是对应传感器的**名义更新周期**，单位为秒：

```cpp
#include "VQF.hpp"

#include <utility>

VQF::Params<float> params{};
VQF::SamplingPeriods<float> periods{
    .gyroscope_seconds = 0.001F,      // 1000 Hz
    .accelerometer_seconds = 0.002F,  // 500 Hz
    .magnetometer_seconds = 0.010F,   // 100 Hz
};

auto created = VQF::Filter<float>::Create(params, periods);
if (!created) {
  const VQF::ConfigError error = created.error();
  // 记录配置错误并停止启动姿态任务。
  (void)error;
  return;
}

VQF::Filter<float> filter = std::move(*created);
```

`Create()` 会检查：

- 周期和参数的正负、有限值及特殊定义域；
- bias Kalman 系数的乘法、除法、上溢和下溢；
- 配置是否能产生有限且有效的派生系数。

失败时不会返回半初始化实例。`InvalidDerivedBiasCoefficients` 表示单个参数看似在
定义域内，但参数组合在当前 `Scalar` 精度下无法安全生成 bias 系数。

参数只能在创建时传入；需要更换参数时，应在受控位置创建新实例并重新完成初始化，
不要修改 `detail::Core` 状态。

## 5. 输入数据契约

### 5.1 单位

| 输入 | VQF 要求 | 常见转换 |
|---|---:|---|
| gyro | rad/s | `deg/s * π / 180` |
| accel | m/s² | `g * 9.80665` |
| mag | 任意一致磁场单位 | 可用 µT、mT 或归一化前的原始标定单位 |

不要把 gyro 的 `deg/s`、accel 的 `g` 直接传入。磁力计虽然不限定绝对单位，但同一
数据流不能中途切换比例或量程。

### 5.2 坐标系

gyro、accel、mag 必须满足：

- 已映射到同一个传感器坐标系；
- 三轴构成右手坐标系；
- 同一物理轴在三种传感器中具有相同正方向；
- 轴交换和符号翻转在 VQF 之外完成。

检查右手系时，应满足 `x × y = z`。只翻转一个轴会把右手系变成左手系，不能通过
后续调参修复。

### 5.3 数值有效性

每个输入分量必须是有限值。`Update()` 是 MCU 热路径，不重复执行 `isfinite()`；
提交 NaN 或正负无穷可能污染内部状态。

建议在传感器适配层统一检查：

```cpp
#include <cmath>

bool IsFinite3(float x, float y, float z) noexcept {
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}
```

发现无效样本时应记录故障并按系统策略丢弃；如果无效值已经提交给 VQF，应修复数据源
后调用 `Reset()` 或替换实例。全零 accel/mag 会按固定上游语义忽略，但全零值不代表
正常物理测量。

## 6. 更新方式

### 6.1 异步数据流

每次只在收到对应传感器的**真实新样本**时调用一次：

```cpp
filter.Update(VQF::GyroscopeSample<float>{{gx, gy, gz}});
filter.Update(VQF::AccelerometerSample<float>{{ax, ay, az}});
filter.Update(VQF::MagnetometerSample<float>{{mx, my, mz}});
```

调用顺序就是状态推进顺序。模块不接收时间戳，也不会根据调用间隔计算动态 `dt`。
禁止为了“凑齐一帧”重复提交旧 accel 或 mag；这会让滤波器误以为传感器产生了额外
测量。

一个典型事件驱动路径如下：

```text
gyro DMA 完成  ──> 单位/轴映射/有限值检查 ──> Update(GyroscopeSample)
accel DMA 完成 ──> 单位/轴映射/有限值检查 ──> Update(AccelerometerSample)
mag DRDY        ──> 标定/轴映射/有限值检查 ──> Update(MagnetometerSample)
```

### 6.2 同步数据流

如果同一采样事件确实同时产生 IMU 数据，可使用组合样本：

```cpp
const VQF::GyroscopeSample<float> gyro{{gx, gy, gz}};
const VQF::AccelerometerSample<float> accel{{ax, ay, az}};
const VQF::MagnetometerSample<float> mag{{mx, my, mz}};

filter.Update(VQF::Imu6Sample<float>{gyro, accel});
filter.Update(VQF::Imu9Sample<float>{gyro, accel, mag});
```

调用顺序固定为：

- IMU6：gyro → accel；
- IMU9：gyro → accel → mag。

不要把不同时间取得的旧数据包装成同步样本。

### 6.3 并发与所有权

一个 `Filter` 实例必须由一个执行上下文串行拥有。不要从 ISR 和任务、两个任务或两个
CPU 核同时调用同一个实例。若 ISR 采集数据，建议把强类型样本放入固定容量队列，
由单一姿态任务按事件顺序调用 `Update()`。

## 7. 输出语义

```cpp
const VQF::Estimate<float> estimate = filter.GetEstimate();
```

| 字段 | 含义 |
|---|---|
| `orientation_3d` | 仅 gyro strapdown；参考系是任意的积分惯性系，短期连续但会随 gyro bias 漂移 |
| `orientation_6d` | gyro+accel；参考系的竖直轴由重力确定，航向仍是任意的 |
| `orientation_9d` | gyro+accel+mag；包含磁航向修正，完整参考系为 ENU |
| `heading_delta_radians` | 9D 相对 6D 使用的磁航向修正量 |
| `gyroscope_bias_rad_per_second` | 当前 gyro bias 估计，传感器坐标系，rad/s |
| `gyroscope_bias_uncertainty_rad_per_second` | bias 最坏方向的不确定度上界，rad/s |
| `rest_detected` | 当前是否满足静止检测条件 |
| `magnetic_disturbance_detected` | 当前磁场是否被判定为受扰 |

如果下游需要随姿态一起发布处理后的 IMU 数据，可直接使用：

```cpp
const auto estimate = filter.GetEstimate();
const auto orientation_6d = filter.GetOrientation6D();
const auto corrected_gyro = filter.GetBiasCorrectedGyroscope(gyro_sample);
const auto filtered_acceleration = filter.GetFilteredAcceleration6D();
```

- `GetOrientation6D()` 只读取 6D 四元数，适合不需要完整 `Estimate` 的高频发布路径。
- `GetBiasCorrectedGyroscope()` 从传感器系 gyro 样本减去当前 bias 估计，输出单位
  为 rad/s；它负责 bias 修正，不额外承担高频低通。
- `GetFilteredAcceleration6D()` 返回同一低通向量经过 `accQuat` 倾角对齐后的值。
  该向量正是 VQF 的倾角观测量，更新后通常接近 `[0, 0, norm]`，不要把它作为
  平移运动的地球系加速度输出。

所有四元数均为标量优先 `[w, x, y, z]`。只有 `orientation_9d` 表示传感器坐标系
相对于完整 ENU 参考系的姿态；3D 使用任意积分参考系，6D 只把竖直轴与重力对齐，
其航向没有绝对参考。不要按 `[x, y, z, w]` 解读，也不要把 9D 直接当作 NED
四元数。

如果控制系统需要机体而不是传感器姿态，应使用经过标定的固定安装旋转，在 VQF 外部
完成传感器坐标系到机体坐标系的四元数组合，并用单元测试确认乘法方向。

## 8. 初始化、复位和时间中断

`Reset()` 保留已验证参数和采样周期，只清除动态状态：

```cpp
filter.Reset();
```

以下情况建议复位：

- IMU 重启、量程或输出数据率发生变化；
- 坐标映射、单位或标定参数发生变化；
- 无效值已经进入过滤器；
- 数据流长时间中断，恢复后不能保证名义周期连续；
- 应用明确开始一段新的独立姿态会话。

复位后 9D 航向和 bias 需要重新收敛。不要用频繁复位掩盖丢样、时序或传感器故障。

## 9. 完整适配示例

下面示例展示适配层的职责。错误计数和复位阈值应由产品故障策略决定：

```cpp
#include "VQF.hpp"

#include <cmath>
#include <numbers>

using FilterF = VQF::Filter<float>;

bool PushGyroscopeDegPerSecond(FilterF &filter, float x, float y,
                              float z) noexcept {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return false;
  }
  constexpr float kDegToRad = std::numbers::pi_v<float> / 180.0F;
  filter.Update(VQF::GyroscopeSample<float>{
      {x * kDegToRad, y * kDegToRad, z * kDegToRad}});
  return true;
}

bool PushAccelerometerG(FilterF &filter, float x, float y,
                        float z) noexcept {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return false;
  }
  constexpr float kStandardGravity = 9.80665F;
  filter.Update(VQF::AccelerometerSample<float>{
      {x * kStandardGravity, y * kStandardGravity,
       z * kStandardGravity}});
  return true;
}
```

示例假定输入轴已经在调用前映射完成，不能直接复制到轴定义不同的传感器驱动。

## 10. 接入验收清单

接入完成后至少验证：

- 编译命令实际使用 C++23；
- gyro 单位是 rad/s，accel 单位是 m/s²；
- 三传感器坐标一致且为右手系；
- 静止时 accel 模长接近当地重力加速度，gyro 接近静态 bias；
- 绕每个正轴旋转时四元数方向符合系统约定；
- 6D 在无磁条件下倾角稳定；
- 9D 在干净磁环境下航向收敛；
- 人为靠近磁铁时 `magnetic_disturbance_detected` 能进入和恢复；
- 异步模式没有重复提交旧样本；
- 数据中断和 IMU 重启路径会执行明确的复位策略；
- 同一实例没有并发更新。

仓库内可复制的验证命令：

```sh
cmake -S Tests/VQF -B /tmp/xr-demo-vqf-test -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug
cmake --build /tmp/xr-demo-vqf-test --parallel
ctest --test-dir /tmp/xr-demo-vqf-test --output-on-failure

cmake --preset ATfE-Debug
cmake --build --preset ATfE-Debug --parallel
```

这些命令分别提供 host 数值/性质测试和 MCU 交叉编译链接证据，不等同于真实硬件
姿态验证。

## 11. 常见接入错误

| 现象 | 优先检查 |
|---|---|
| 静止时姿态持续翻转或倾角错误 | accel 单位、重力方向、左右手坐标系、轴符号 |
| 航向旋转方向相反 | mag/gyro 轴映射、ENU/NED、四元数乘法方向 |
| 运动速度明显不对 | gyro 是否仍为 deg/s，采样周期是否填成频率 |
| 6D 正常但 9D 跳变 | 磁力计标定、三轴对齐、附近磁性材料和电流 |
| 静止检测始终不成立 | gyro bias、单位、噪声、`biasClip` 和 rest 参数 |
| 偶发后全部输出变 NaN | 上游输入是否出现 NaN/Inf，错误路径是否缺少复位 |
| 多频率接入后结果变差 | 是否重复提交旧 accel/mag，名义周期是否对应真实 ODR |

先修复数据契约和时序，再进入参数调节。

## 参考

- [VQF 官方 FAQ：单位、四元数顺序和 ENU 坐标系](https://vqf.readthedocs.io/en/latest/faq.html)
- [VQF 官方参数说明](https://vqf.readthedocs.io/en/latest/ref_cpp_params.html)
- [本模块公开 API](../VQF.hpp)
- [本模块参数定义](../VQFParams.hpp)

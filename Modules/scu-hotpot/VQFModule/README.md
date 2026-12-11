# VQF 模块

`VQFModule` 持有在线 VQF 6D 姿态解算器及其处理线程。完整算法实现位于本模块
下的 `Algorithm/VQF`，因此 `VQFModule` 可作为独立仓库维护。模块接收成对的 BMI088
加速度和陀螺仪 Topic，并在 `vqf_output` 上发布 `VqfOutput` 数据类型。

## 模板参数

VQFModule 支持模板化的浮点精度类型：

- `scalar_type`: `float`（默认）或 `double`

通过 `template_args` 在 YAML 中配置。使用 `float` 可减少内存占用和计算开销；使用 `double` 可提高数值精度。

## 配置参数

### 基础配置

```yaml
modules:
  - module: scu-hotpot/VQFModule
    id: vqf
    template_args:
      - float
    args:
      - accelerometer_topic_name: "bmi088_accl"
      - gyroscope_topic_name: "bmi088_gyro"
      - output_topic_name: "vqf_output"
      - sampling_period_seconds: 0.0005f
      - vqf_params: '{}'
      - input_queue_depth: 16
      - task_stack_depth: 4096
      - task_priority: LibXR::Thread::Priority::HIGH
      - start_thread: true
```

默认值来自公开 C++ 构造接口。`start_thread=false` 允许主机测试直接调用 ProcessOne；固件产品显式使用 true 启动处理线程。


### VQF 算法参数

不调整参数时使用空初始化表达式 `{}`。当前 XRobot 对非空结构体配置要求按声明顺序列出全部字段；调参时复制下面的完整列表，并按建议修改对应字段。

模块通过 `vqf_params` 字段完全暴露 VQF 算法的所有 26 个参数，支持针对不同应用场景的精细调优。

#### 完整参数列表（含默认值）

```yaml
# 下列片段为模块 args 列表中的一项：
- vqf_params:
    # 时间常数
    tauAcc: 3.0                          # 加速度计时间常数（秒），控制倾斜角收敛速度
    tauMag: 9.0                          # 磁力计时间常数（秒），6D IMU 不使用

    # 偏置估计开关
    motionBiasEstEnabled: true           # 运动时陀螺偏置估计
    restBiasEstEnabled: true             # 静止时陀螺偏置估计
    magDistRejectionEnabled: true        # 磁干扰抑制开关（6D 不使用）

    # 偏置估计参数
    biasSigmaInit: 0.5                   # 初始偏置不确定性（rad/s）
    biasForgettingTime: 100.0            # 偏置遗忘时间（秒）
    biasClip: 2.0                        # 偏置最大值限制（rad/s）
    biasSigmaMotion: 0.1                 # 运动时偏置估计噪声（rad/s）
    biasVerticalForgettingFactor: 0.0001 # 垂直轴偏置遗忘因子
    biasSigmaRest: 0.03                  # 静止时偏置估计噪声（rad/s）

    # 静止检测参数
    restMinT: 1.5                        # 最小静止时间（秒）
    restFilterTau: 0.5                   # 静止检测滤波器时间常数（秒）
    restThGyr: 2.0                       # 陀螺静止阈值（deg/s）
    restThAcc: 0.5                       # 加速度计静止阈值（m/s²）

    # 磁力计参数（6D IMU 不使用，保留供 9D 扩展）
    magCurrentTau: 0.05                  # 当前磁场滤波时间常数（秒）
    magRefTau: 20.0                      # 参考磁场更新时间常数（秒）
    magNormTh: 0.1                       # 磁场模长阈值
    magDipTh: 10.0                       # 磁倾角阈值（度）
    magNewTime: 20.0                     # 新磁场接受时间（秒）
    magNewFirstTime: 5.0                 # 首次磁场接受时间（秒）
    magNewMinGyr: 20.0                   # 最小陀螺幅度（deg/s）
    magMinUndisturbedTime: 0.5           # 最小无干扰时间（秒）
    magMaxRejectionTime: 60.0            # 最大干扰抑制时间（秒）
    magRejectionFactor: 2.0              # 干扰抑制因子
```

## 参数调优建议

将下列调整应用到上方完整 vqf_params 列表：

| 场景 | 建议调整 |
|---|---|
| 快速响应 | tauAcc=1.5、biasSigmaMotion=0.15、restThGyr=3.0、restThAcc=0.8 |
| 平滑稳定 | tauAcc=5.0、biasSigmaMotion=0.05、restThGyr=1.5、restThAcc=0.3 |
| 高振动 | restBiasEstEnabled=false、biasSigmaMotion=0.2、restThGyr=5.0、restThAcc=1.0 |

### 高精度场景

需要更高数值精度的应用：

```yaml
modules:
  - module: scu-hotpot/VQFModule
    id: vqf_double
    template_args:
      - double
    args:
      - accelerometer_topic_name: "bmi088_accl_double"
      - gyroscope_topic_name: "bmi088_gyro_double"
      - output_topic_name: "vqf_output_double"
      - sampling_period_seconds: 0.0005
      - vqf_params:
          tauAcc: 4.0
          tauMag: 9.0
          motionBiasEstEnabled: true
          restBiasEstEnabled: true
          magDistRejectionEnabled: true
          biasSigmaInit: 0.3
          biasForgettingTime: 100.0
          biasClip: 2.0
          biasSigmaMotion: 0.1
          biasVerticalForgettingFactor: 0.0001
          biasSigmaRest: 0.03
          restMinT: 1.5
          restFilterTau: 0.5
          restThGyr: 2.0
          restThAcc: 0.5
          magCurrentTau: 0.05
          magRefTau: 20.0
          magNormTh: 0.1
          magDipTh: 10.0
          magNewTime: 20.0
          magNewFirstTime: 5.0
          magNewMinGyr: 20.0
          magMinUndisturbedTime: 0.5
          magMaxRejectionTime: 60.0
          magRejectionFactor: 2.0
      - input_queue_depth: 16
      - task_stack_depth: 4096
      - task_priority: LibXR::Thread::Priority::HIGH
      - start_thread: true
```

## 数据流

输入向量类型为 `Eigen::Matrix<Scalar, 3, 1>`，发布者和实例的 Scalar 必须一致。BMI088 当前发布 float，double 实例需要应用侧将数据转换后发布到独立的 double Topic。陀螺仪单位为 rad/s，加速度单位为 g。
模块在 VQF 更新前将加速度转换为 m/s²；发布的加速度仍是保留重力分量的原始 IMU
坐标系数据。输出 Topic 的消息时间戳沿用配对后的 BMI088 输入时间戳。

每个输入 Topic 必须只有一个串行发布者，当前 BMI088 驱动满足这一要求。回调函数只做
有限值检查、时间戳配对、队列入队和通知，不执行 VQF 解算。固定容量队列满时丢弃最新
的完整样本对，且不会阻塞输入发布者。

## 输出格式

```cpp
template <typename Scalar>
struct VqfOutput
{
  VQF::Quaternion<Scalar> orientation_6d;  // 6D 姿态四元数 [w, x, y, z]
  VQF::Vector3<Scalar> bias_corrected_angular_velocity_sensor_rad_per_second;
  VQF::Vector3<Scalar> acceleration_imu_meters_per_second_squared;
};
```

四元数为传感器坐标系到 6D 地球坐标系的旋转（标量优先 `[w, x, y, z]`），竖直轴由重力确定，航向任意（无磁力计参考）。

## 集成

通过 XRobot 配置添加模块，然后重新生成模块入口：

```bash
xrobot_add_mod scu-hotpot/VQFModule@main
xrobot_gen_main
```

模块不会查找或初始化 BMI088 硬件，使用 `VqfOutput` 数据契约。

## 参考

- VQF 算法论文：[VQF: Highly Accurate IMU Orientation Estimation with Bias Estimation and Magnetic Disturbance Rejection](https://arxiv.org/abs/2203.17024)
- VQF 官方实现：https://github.com/dlaidig/vqf
- 完整参数说明：`Algorithm/VQF/VQFParams.hpp`

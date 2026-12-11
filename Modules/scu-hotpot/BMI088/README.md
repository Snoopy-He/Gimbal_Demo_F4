# BMI088

## 1. 模块作用
BMI088 IMU 驱动模块。负责传感器初始化、数据采样解析和温控输出。
Manifest 描述：博世 BMI088 6 轴惯性测量单元（IMU）的驱动模块 / Driver module for Bosch BMI088 6-axis Inertial Measurement Unit (IMU)

## 2. 时间戳约定

`bmi088_gyro` 与 `bmi088_accl` 使用同一次 gyro data-ready interrupt 采集到的时间戳发布。payload 中不再额外携带采样时间，消费者应读取 Topic envelope timestamp。

## 3. 主要函数说明
1. Init: 初始化 BMI088 寄存器与工作模式。
2. ThreadFunc: 等待 gyro INT，采样并用 gyro INT 时间戳发布陀螺仪/加速度数据。
3. RecvAccel / RecvGyro + ParseAccelData / ParseGyroData: 读取并解析原始数据。
4. ControlTemperature: 温控 PID 输出。
5. CommandFunc: 命令行查看模块状态。

## 4. XRobot 1.0 interface

The constructor receives SPI, accelerometer CS, gyroscope CS, gyroscope interrupt GPIO,
and heater PWM references. It no longer looks up hardware aliases or registers with an
application manager. `OnMonitor()` is called by the generated product entry.

```sh
xrobot -C src/targets/h723-demo/xr instance add scu-hotpot/BMI088 --id bmi088
xrobot -C src/targets/h723-demo/xr instance set bmi088 args.spi spi2
xrobot -C src/targets/h723-demo/xr instance set bmi088 args.cs_accl ACCEL_CS
xrobot -C src/targets/h723-demo/xr instance set bmi088 args.cs_gyro GYRO_CS
xrobot -C src/targets/h723-demo/xr instance set bmi088 args.int_gyro GYRO_INT
xrobot -C src/targets/h723-demo/xr instance set bmi088 args.pwm pwm_tim3_ch4
xrobot -C src/targets/h723-demo/xr gen
```

`instance add` writes the complete argument list and defaults from the C++ declaration.
The old `gyro_freq` key maps to the constructor argument `freq`. Rotation is a value
configuration, for example `'{1.0f, 0.0f, 0.0f, 0.0f}'`. PID and heater settings retain
the old defaults; edit them explicitly for the actual device when testing hardware.
The example product is `src/targets/h723-demo/xr/User/RobotConfig/batch-2.yaml` in the BSP workspace.

No RamFS or database object is required by this constructor. Module requests pin local
migration commits; these commits have not been pushed to the original remote.

## 共享寄存器编解码

`Wire.hpp` 使用普通固定 codec 解码三轴小端 int16，温度使用共享 Msb0 位读取及
11 位符号扩展。加速度读取边界显式跳过 dummy byte，温度取寄存器 0x22/0x23；
陀螺仪无 dummy byte。量程、旋转、校准、单位和全零加速度处理保持原行为。
任一 SPI 读取失败均跳过本次两路 Topic 发布，成功零角速度仍发布零。

独立测试：`cmake -S src/targets/h723-demo/xr/Modules/scu-hotpot/BMI088/tests -B build/bmi088-tests`，
随后 build/ctest；XMake 入口为 `bmi088-tests/run`。假 SPI 覆盖原始寄存器、失败和
旋转。仅测试构建用 `no_threads.hpp` 抑制采集线程启动，并通过 friend 访问单次采集；
生产构造及线程行为未改变。测试目标保留寄存器常量的预存未使用声明，局部关闭该警告。

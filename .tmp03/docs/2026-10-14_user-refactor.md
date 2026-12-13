# INFANTRY01 User 重构说明

日期：2026-10-14。仅统一目录和依赖方向；云台、底盘仍是两个独立工程。

## 后续改哪里

优先修改 `User/config` 调参、`User/task` 实现动作。电机协议、CAN 聚合和具体传感器驱动继续使用 `Modules`；本轮没有更新 LibXR、Modules、YAML、CubeMX 或 Core。

```text
User/
  boot.h / boot.cpp       启动桥接，保留常驻 boot 线程
  app_main.cpp            LibXR 外设、硬件容器和模块装配
  config/
    gimbal_config.hpp     两轴、限位、补偿、输出和任务运行参数
    axis_config.hpp       轴控制内部阈值
    smc_config.hpp        yaw 滑模参数
    shot_config.hpp       摩擦轮、拨弹、发射任务参数
    remote_config.hpp     遥控量程、死区和超时
    imu_config.hpp        IMU 滤波、姿态更新和输出参数
  driver/
    axis.hpp/.cpp         轴控制封装、PID 与 SMC 调用
    smc.hpp               原滑模计算内核
    low_pass.hpp          原低通工具
    motor_units.hpp       原单位换算辅助
    rc.hpp                遥控 Topic 适配
    imu.hpp/.cpp          BMI088 数据与原姿态解算、滤波
    debug.hpp/.cpp        终端命令、连续输出、欧拉角观测变量
    health.hpp/.cpp       控制心跳、原自检及看门狗
    task_loop.hpp         周期等待、实际 dt、任务定义
  task/
    gimbal_task.hpp/.cpp  云台初始化与执行、模块更新线程
    shot_task.hpp/.cpp    发射初始化、摩擦轮与拨弹执行
```

[已核验 E1] 配置只定义参数/类型，不创建线程；任务初始化函数使用这些值调用 LibXR 创建线程。driver 不包含 task 头文件，通过必要的回调/端口接入执行上下文。没有新增 application/service/control 层或通用 tasks 启动层。

boot 只负责 C/RTOS 到 C++ 入口及常驻线程。app_main 的外设、硬件容器和模块装配仍保留在生成器入口，不移入任务，不让其栈上对象提前销毁。本地仍是 HardwareContainer API；官网新示例不能直接视为本地接口升级要求。参考[官方主函数生成说明](https://xrobot.work/docs/proj_man/proj-man-gen-main)。

## 不变的功能

- yaw 继续 SMC，pitch 继续原 PID；没有换算法或重新调参。
- 保留 yaw/pitch 80/70 deg/s、±90/±60 deg、0.3/1.6 Nm 运行输出上限、pitch 重力补偿 0.31 Nm。
- SMC 内核逐运算迁移，原电流计数到力矩换算位置和顺序保留。
- shot 的电机与状态机、参数、遥控触发方式不变；没有合并成底盘工程。
- 原 IMU 计算从 debug 分离到 imu；命令和输出集中到 debug。仍在原调用线程、原周期执行，没有擅自把输出另起线程。
- 保留 g_imu_roll、g_imu_pitch、g_imu_yaw 的 C 符号和 volatile 声明，便于原调试器观察；这不把 volatile 当作跨线程同步。
- 云台原来的控制/模块/发射线程创建顺序、周期、优先级和栈不变。

[已核验 E2] task_loop 只是周期调度工具，负责固定节拍等待、实测 dt 和统计，不承载电机故障策略。底盘异常周期停机、云台部分异常 dt 回退仍按各自原路径处理；health 接管原心跳和看门狗，不统一两板的处理策略。

原终端命令、CSV/欧拉角输出格式、参数数值、算法函数和主要状态机已做迁移前后源码对照。它们的通过不等于全部机器指令或运行时间逐周期相同。

## 验证覆盖

| 证据 | 已执行检查 | 结果 |
| --- | --- | --- |
| E1 | 两板部署文件 SHA256 对暂存树；旧路径对可恢复备份 | 通过 |
| E2 | 两板函数体、参数、命令、格式、循环及线程顺序对照 | 186 项通过 |
| E3 | Chassis 原控制基线与新控制/放行主机回归 | 通过；解算 1331 组，功率 3000 组及斜坡、停机等 |
| E4 | 原/新 SMC 原始输出和滑模面逐值对照 | 100000 组随机 + 15 组边界通过 |
| E5 | 部署后控制、放行、SMC 三套测试，ASan/UBSan | 通过；ASAN_OPTIONS=handle_segv=0:detect_leaks=0，不含泄漏检测 |
| E6 | 两板 ARM GCC 13.3.1 Debug/Release 编译链接 | 全部通过 |
| E7 | 两板 Core/Drivers/Middlewares/Modules 聚合 SHA256 对重构前 | 全部一致；底盘另有 2323 项依赖清单通过 |

```text
工程/配置            RAM(B) FLASH(B)  ELF SHA256
Chassis Debug        77024  108504    925262694D4AE0464DEC646A452EB281E3FA1E93A4DF7F0298399F0A2A68AAE9
Chassis Release      77008   88536    768202E46DCA5F369455140695B51642BAF4062F1CD99BC32A1F426DBAB9D30A
INFANTRY01 Debug     63112  153820    3F37751121A7F045D4AFFD1856C1ED8329C5BE8067A8A5054B61243C1D04CFA2
INFANTRY01 Release   63120  124740    8EFC4BBD39C8B3FB63EC23311A7428975ADB344A7C08156FA37CE03827633777
```

[已核验 E6] 对应重构前 Debug：Chassis RAM=77000 B/FLASH=108336 B；INFANTRY01 RAM=63080 B/FLASH=153476 B。新增上下文端口带来小幅静态存储变化，没有增加控制线程。链接 RAM 用量不代表运行期线程剩余栈。

## 如何复验

在本工程根目录执行：

```powershell
$env:PATH = 'D:/STM32CubeCLT_1.19.0/GNU-tools-for-STM32/bin;D:/STM32CubeCLT_1.19.0/Ninja/bin;D:/STM32CubeCLT_1.19.0/CMake/bin;' + $env:PATH
cmake --preset Debug
cmake --build --preset Debug --parallel 4
cmake --preset Release
cmake --build --preset Release --parallel 4
```

跨板迁移对照脚本保存在本次备份目录，不作为固件依赖：

```powershell
powershell -NoProfile -File C:/Users/13027/Desktop/infantry/tmp/dual_user_refactor_20261014/verify_deployed.ps1
```

该脚本需保留 before/project/retired；后续主动改参数会使基线对照失败，届时按新修改审阅，不覆盖新代码去强求旧哈希。底盘主机命令见其 README；云台 SMC 单项测试：

```powershell
wsl -d Ubuntu-20.04 --exec g++ -std=c++17 -Wall -Wextra -Werror -O2 -I/mnt/c/Users/13027/Desktop/RM/INFANTRY01/User /mnt/c/Users/13027/Desktop/RM/INFANTRY01/Tests/test_smc.cpp -o /mnt/c/Users/13027/Desktop/RM/INFANTRY01/build/test_smc
wsl -d Ubuntu-20.04 --exec /mnt/c/Users/13027/Desktop/RM/INFANTRY01/build/test_smc
```

## 修改与恢复

备份根：`C:/Users/13027/Desktop/infantry/tmp/dual_user_refactor_20261014/INFANTRY01`。

- before：重构前当前工作区源码，不是 Git 历史版本。
- project：新布局暂存树，与部署源码逐文件核对。
- retired：移出旧路径的文件；没有直接删除这些文件。
- baseline_objects：旧 Debug ELF 和已收集的对象/栈报告。
- 每个路径及源文件哈希见 [修改清单](2026-10-14_user-refactor-files.csv)。构建另会更新 build/Debug、build/Release 下的派生文件。

恢复时先备份后续改动，再按清单把旧同名文件复制回去，将本轮新增源文件移出工程，最后重新配置构建。不能只把 retired 复制回去而保留新任务，否则递归源码收集会同时编译新旧实现。没有执行自动回退、Git 提交或清理用户改动。

## 未覆盖项和既有限制

[未验证] 本轮没有烧录、连接探针或驱动实车。待实机验收：启动默认状态、遥控放行/停机与静默失联、各电机反馈/轮向、两轴及发射响应、IMU 输出、线程栈与实际周期、看门狗复位和温升。使用新 ELF 后应重新加载调试符号，不能沿用旧变量地址。

[已核验 E2] 原 RemoteControl 无效候选帧沿用旧结果、CanManager 陈旧命令停止发帧而不是主动补零帧等既有行为没有趁重构修改；这不是覆盖所有通信故障的保护证明。云台原跨上下文共享状态及直接停轴策略也未扩展修复。所需同步机制变更、故障注入和功率标定留作独立工作，避免在“功能不变”重构中混入策略变化。

本次按工程纪律技能采用原工作区备份、函数/常量对照和真实构建；文档技能用于按“改哪里—如何验证—如何恢复”组织说明。验证与自审来自当前代理及工具，不宣称多人审查或实机验收。

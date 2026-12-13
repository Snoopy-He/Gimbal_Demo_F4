# BF-20261019-vision-startup：启动时基被全局互斥锁屏蔽

源代码修复和主机回归已通过；修复后的实板启动、无 USB 冷启动和电机在线状态尚未验收，不能把编译通过当作实机通过。

## 问题与证据

| 证据 | 观测 / 文件 | 结论 |
| --- | --- | --- |
| E1 | J-Link 602711223，VTarget 约 3.27 V；SWD DPIDR `0x2BA01477`；RTT RAM 扫描未找到控制块 | [V] SWD 可连接；RTT 尚未建立，不能据此判断 CAN 接线 |
| E2 | PC `0x08002CC8` / LR `0x08002CEB`；启动栈返回地址依次解析到 `USB_SetCurrentMode`、`HAL_PCD_Init`、`MX_USB_OTG_FS_PCD_Init`、`main` | [V] 抓取现场位于 USB 初始化的 `HAL_Delay()` 等待循环，未进入 boot/云台任务 |
| E3 | `uwTick=1`，10 次 250 ms 间隔采样不变；`BASEPRI=0x50`、`PRIMASK=0`、`uwTickPrio=15`、`uxCriticalNesting=0xAAAAAAAA`；CFSR/HFSR 均为 0 | [V] HAL 时基中断被启动前 FreeRTOS 临界区屏蔽；不是已观测到的 HardFault |
| E4 | 修复前 `User/driver/vision.cpp` 全局 `LibXR::Mutex fire_mutex`；其初始化函数在 ELF `0x0800E91E` 调用 `LibXR::Mutex::Mutex()`；该构造函数调用 `xQueueCreateMutex` | [V] 视觉共享锁在 `main()` 前创建，进入 RTOS 临界区；与 E2/E3 形成启动死锁链 |
| E5 | 新增启动回归对修复前源码触发 `RTOS_MUTEX_BEFORE_TASK_CONTEXT`，对修复后源码通过 | [V] 已复现旧初始化缺陷并验证新锁的初始化时机；IO/RTOS 为主机模拟 |
| E6 | 对旧/新 Release ELF 的 40 个 `.init_array` 入口进行反汇编直接调用图检查：旧版存在视觉全局构造到 `LibXR::Mutex::Mutex()` 的路径，修复版为 0 条 | [V] 本补丁移除了该启动前建锁路径；检查不覆盖间接函数指针调用 |

此前用 Debug 符号读出的 CAN 状态 `255` 等值不是有效的 CAN 故障证据。实测调用地址与本地旧 Release 符号吻合；没有执行整片 Flash 与 ELF 的逐字节比对，不将其表述为镜像哈希已验证一致。

## 最小修复

- 将全局 RTOS 锁改为 `FireMutex()` 中的函数内静态锁，不在全局构造期执行 RTOS API。
- 新增 `InitVisionState()`，在 boot 任务的 `StartGimbal()` 开头显式预初始化，早于 control/module/shot 线程创建。工程使用 `-fno-threadsafe-statics`，因此不依赖多个线程并发首次构造。
- 共享快照的读写仍使用同一把锁；不删除同步保护，不强制清除 BASEPRI，不改变 TIM7 优先级。
- USB 不连接时不接受视觉目标；总使能、遥控和电机反馈满足条件时，遥控路径仍可用。没有增加“等待 USB 主机”或“必须收到视觉帧”的使能条件。
- yaw/pitch ID、控制算法、增益、输出上限、遥控映射和发射许可均未修改；LibXR、Modules、LibHT 不升级、不改动。

## 修改路径

| 类别 | 路径 |
| --- | --- |
| 修改 | `User/driver/vision.cpp` |
| 修改 | `User/driver/vision.hpp` |
| 修改 | `User/task/gimbal_task.cpp` |
| 新增 | `Tests/run_startup_tests.py` |
| 新增 | `Tests/vision_startup/libxr.hpp` |
| 新增 | `Tests/vision_startup/hardware.hpp` |
| 新增 | `Tests/vision_startup/VisionLink.hpp` |
| 新增 | `Tests/vision_startup/startup_test.cpp` |
| 新增 | `docs/2026-10-19_fix-vision-startup-report.md` |

测试文件不参与 MCU 固件构建。

## 验证覆盖

| 项目 | 状态与范围 |
| --- | --- |
| 旧源码负例、新源码启动回归 | tool-verified：真实 `vision.cpp`，仅替换 IO/RTOS、移除 GCC9 不支持的日志字符串模板参数 |
| 无 USB 遥控 | tool-verified：18 组在线/拨杆组合；无 IMU、无 VisionLink 对象；总使能满足时不停止遥控 |
| 视觉与手动 | tool-verified：有效视觉接管、手动优先、USB 断开退回手动路径、off/resume |
| 共享状态 | tool-verified：显式预初始化后始终只构造一把锁；20000 次并发快照读写；ASan/UBSan |
| 既有回归 | tool-verified：协议、坐标/遥控、真实 Shot 成员逻辑、SMC 100000 随机及 15 边界、视觉原模式测试通过 |
| 暂存副本 Debug / Release | tool-verified：GNU 14.3.1、CMake 4.3.1，分别编译链接通过 |
| ARM 启动构造检查 | tool-verified：旧 ELF 可找到缺陷调用路径，新 ELF 中该路径消失；辅助脚本位于备份目录 `CheckInit.cjs` |
| 暂存 Debug | RAM 65792 B，Flash 193056 B |
| 暂存 Release | RAM 65744 B，Flash 152172 B |
| 固定版本 | tool-verified：`tools/regenerate.ps1 -VerifyOnly`，2350 个依赖文件及 USB/CAN 配置检查通过 |
| 修复后实板与无 USB 冷启动 | not-run：尚未烧录修复固件 |

可复现的主机回归（无需升级依赖）：

```powershell
wsl.exe -d Ubuntu-20.04 -- python3 /mnt/c/Users/13027/Desktop/RM/INFANTRY01/Tests/run_startup_tests.py
./Tests/run_vision_tests.ps1 -VisionSource C:/Users/13027/Desktop/robot_vision2026-main-79f0cb2b159112877e8fc4c3d5f4106fbaed535e
./tools/regenerate.ps1 -VerifyOnly
```

## 实板验收顺序

1. 清空弹丸，两个上方拨杆放中档，准备断电手段。
2. 烧录同一份 Debug ELF 并保持插件选择该 ELF；烧录需单独确认。
3. 先不接 C 板 USB，仅保留主电源和 J-Link：读取递增的时间、任务心跳、RTT 的 `rc` / `armed` / `axis` / `vision`，确认没有卡在 USB 初始化。
4. 读取 CAN 反馈和错误计数。确认两轴在线后再由操作者小幅手动测试右上总使能和中档停止；本次修复不自动使能。
5. 拔除 J-Link、USB，仅主电源冷启动，由操作者验收遥控；再进行视觉联调。

双上档仍可能启动摩擦轮并满足视觉发射许可；本补丁没有更改这些规则。遥控坏帧续期、旧调参并发写入、IMU 外参待校准等既有问题不属于本次修改，不能据此宣布带弹自瞄验收完成。

## 备份、审查与回滚

- 状态：当前会话自审和工具验证，非多人签名；等待用户实机验收。
- Git：未创建 commit/tag。原工程已有大量未提交内容，仅写回以上列出的路径。
- 修改前副本：`C:/Users/13027/Desktop/infantry/tmp/BF-20261019-vision-startup/before/`。
- 修改前 SHA256：
  - `vision.cpp`：`B0367777DF00615DE69F9984BCD93B4D433F0B88518F37DE69954BDABB5AB0A5`
  - `vision.hpp`：`59D119CDE7C0E86440BFBF56CA88C2412D8093767941E2C2958DF5CCB5ACB182`
  - `gimbal_task.cpp`：`47BFCD40AC9B884CEC86B1794D9BADE916980C0CB2D7094C1129DBACB4CEFBB6`
- 如需回滚，先停止电机，由操作者确认没有后续重叠修改，再用 `before/` 中对应的三个文件覆盖原路径并重编译。回滚源码不会自动回滚板上固件；本次不自动执行回滚或删除测试。

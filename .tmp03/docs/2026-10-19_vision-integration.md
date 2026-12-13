# 云台视觉对接与台架联调

仅 INFANTRY01；底盘工程、视觉源码、已有 Modules 和 LibXR 不作修改。新增 USB CDC 驱动、独立 VisionLink 和视觉执行适配。

**本版操作已变化：不再需要 `go`。右上拨杆上档使能，左上上档会启动摩擦轮并请求视觉工作；视觉满足条件可自动拨弹。首次验证必须先清空弹丸、架空机构，保留物理断电。** 本次未自动烧录、未执行实机动作。

**整链路复核未通过实机验收，且查到既有缺项：CAN1 TX/SCE 中断未配置、RemoteControl 坏帧可能续期旧状态、终端参数写入仍跨线程。详见第 9 节；编译和离线测试通过不能覆盖这些缺项。** 本轮核查没有擅自更改已有模块或 CubeMX 生成文件。

## 1. 遥控操作

以下是 DT7 固件通道约定；实机用 `rc` 核对拨杆原始值，再开始运动。[E4]

| 控件 | 位置/动作 | 执行结果 |
| --- | --- | --- |
| 右上三挡拨杆 `s[0]` | UP，原始值 1 | 总使能；不需要 RTT `go` |
| 右上三挡拨杆 | MID=3 / DOWN=2 / 无效值 | 云台和发射停止 |
| 左上三挡拨杆 `s[1]` | UP=1 | 默认上报自瞄模式 1；摩擦轮启动 |
| 左上三挡拨杆 | MID / DOWN | 视觉空闲 0；可手动控制云台，摩擦轮停止 |
| 右手摇杆 | 左右 / 上下 | yaw / pitch；沿用原方向、速度和限位 |
| 右手摇杆 | 任一轴超过 0.05 死区 | 手动优先，退出视觉接管并取消该视觉未完成拨弹 |
| 遥控拨轮 | 原始值小于 -100 | 摩擦轮就绪后手动拨弹，优先于视觉请求 |
| 遥控拨轮 | 任一方向绝对值大于 100 | 不启动新的视觉拨弹；正向不代表手动开火 |
| 遥控无更新 | /remote 超过当前遥控层 100 ms 阈值未更新 | 撤销总使能，不保留视觉独立运行；坏帧续期缺陷见第 9 节 |

“右上拨杆”和“右手摇杆”是两种控件。单独右上 UP、左上 MID，可先测试纯手动 yaw/pitch。手动/视觉不另设控制权切换档；遥控在线但摇杆居中不阻止视觉。

上电/恢复使能及手动与视觉交接时以当前编码器反馈重新种目标，避免跳回旧目标；这不等于机械回零。[E4]

## 2. RTT 观测与停止

RTTLogger 保持终端/日志用途，USB 只承载二进制视觉帧，不混入 printf。[E7]

```text
rc
armed
axis
shot
vision
```

- `rc`：检查 s0/s1 是否符合上表；`armed` 的 `motion_go` 是实际总许可，不是还要执行的命令。
- `axis`：编码器目标、反馈、误差、速度、输出；yaw 仍为 SMC，pitch 仍为原位置 PID。
- `shot`：三台发射电机在线、摩擦轮就绪、拨弹误差和 `vision_fault`。
- `vision`：USB/别名绑定、有效帧龄、序号、拒绝次数、发送请求、当前工作模式、目标/速度/加速度、开火许可和停止状态。`stop` 为 RTT 锁止，`gate_stop` 还包含遥控停机条件。

```text
off
```

`off` 锁存停止；仅把右上拨杆重新上拨不会清除。恢复顺序：左上 MID/DOWN，保持遥控在线，输入 `vision resume`，再按需右上 UP、左上 UP。

```text
vision color 1
vision color 2
```

填敌方颜色：1 红、2 蓝，0 未知。默认未知，视觉使用其配置兜底，不擅自假设本方阵营。

正常遥控只选空闲/自瞄。协议保留小符/大符：左上先置 MID/DOWN，再用 `vision mode 2` 或 `vision mode 3` 预选，左上 UP 才生效。恢复普通自瞄需在左上空闲时 `vision mode 1`。`vision mode 0` 预选空闲，不能绕过右上总使能。[E4]

## 3. USB 与时钟

当前 CubeMX 生成文件已启用 OTG FS Device_Only，PA11 DM / PA12 DP，OTG_FS 中断 5/0，关闭 VBUS sensing 和 SOF。不要再开启 ST USB_DEVICE、USB_HOST 或 USBX 叠加另一套栈；USB 类和端点由本地 LibXR XRUSB 管理。[E7]

已核对：HSE=12 MHz，PLLM=6、PLLN=168、PLLP=2、PLLQ=7；SYSCLK=168 MHz，APB1=42 MHz，USB=48 MHz。CAN 原 prescaler=3、BS1=9、BS2=4，对应 1 Mbps。

参考：[LibXR STM32 生成说明](https://xrobot.work/en/docs/code_gen/stm32/stm32-code-gen-uart)、[STM32 USB 设备驱动](https://xrobot.work/en/docs/xrusb/plat_ep_dev/xrusb-plat-dev-stm32)。本实现按工程自带 API 编译，不替换为网页最新版本。

使用 C 板原生 USB 数据线连接视觉机，视觉侧选真实 `/dev/ttyACM*`，名义 115200 / 8N1。此固件以主机 DTR 置位判定端口可用；测试工具若未打开 DTR，会显示 `usb=0`。描述符 VID/PID 为 0483/5740，序列号由 MCU UID 生成。

本次没有物理枚举验证。出现无首包时依次看：数据线/端口权限、`bound`、`usb`、IMU 有效性、45 字节与 CRC。帧发送计数不代表视觉已经接收确认。

## 4. 报文与坐标

与提供的《步兵电控通信对接.md》和 `robot_vision2026/io/gimbal/gimbal.hpp/.cpp` 对齐。[E1/E2/E3]

| 方向 | 固定格式 |
| --- | --- |
| 电控上行 | 45 字节：SP、工作模式、敌方颜色、q(wxyz)、yaw、yaw_vel、pitch、pitch_vel、弹速、累计拨弹完成计数、打符确认计数、CRC16 |
| 视觉下行 | 31 字节：SP、控制模式、fire、yaw/速度/加速度、pitch/速度/加速度、shoot_count、CRC16 |
| 多字节数 | 小端，float 为 IEEE754 32 位；角度 rad，角速度 rad/s，加速度 rad/s² |
| CRC16 | 初值 FFFF、反射多项式 8408、无最终异或；`123456789` 为 6F91 |

下行 mode=0 忽略目标，不把零值当回零；只使用完整、CRC 正确且有限的目标。按字节流处理半包/粘包，不能把一次 USB 包当成一帧。

姿态是机体到参考系四元数，ZYX 提取角度，yaw 连续累计，pitch 正向低头。BMI088 随枪管俯仰。**当前安装外参单位四元数、电机方向 +1 是用户允许的暂定值，并非实测结果。** 配置在 [vision_config.hpp](../User/config/vision_config.hpp)：

- `kBodyToImuWxyz`：枪管机体系到 IMU 机体系的固定安装旋转。
- `kMotorSign[2]`：协议轴正向到编码器轴正向的符号。
- `kFrameEnabled`：允许视觉参考转换；为 false 时通信仍在，但不接管。
- `kCommandTimeoutMs=100`、`kImuTimeoutMs=100`：超时初值，需双方实测确认。
- `kMaximumSpeedDps={80,70}`：视觉位置目标推进限速；继续受原机械限位约束。
- `kMaxRateRadS=8`、`kMaxAccRadS2=100`：下行运动字段有效范围，超过则不采用目标。
- `kAimToleranceRad=0.02`：发射附加瞄准误差门限。
- `kInertiaNmPerRadS2={0,0}`：加速度前馈接口已接入，因惯量未辨识，当前贡献为零。不可声称已实现有效惯量补偿。

绝对参考转换：`编码器目标 = 当前编码器角 + motor_sign × (视觉目标 - 当前 IMU 角)`；速度同样补偿编码器与 IMU 角速度差。yaw SMC 使用目标速度形成速度误差；pitch PID 加入对应 D 目标速度项。重力补偿、SMC 参数、输出上限 yaw 0.3 Nm / pitch 1.6 Nm 不改。[E5/E9]

这仍是本地编码器位置控制加视觉参考适配，不等于直接重写成 IMU 内环；底盘大幅转动、安装误差、陀螺漂移时需要实测。BMI088 无磁航向约束，yaw 长时漂移不会被此通信模块消除。

`bullet_speed=0` 表示没有测速；视觉自行按现有代码兜底。`bullet_count` 统计拨弹完成动作，不是传感器确认弹丸出膛；线上 uint16_t 按其位宽截取。原始 uint32 计数可由 `shot` 查看。

## 5. 视觉开火与打符会话

右上总使能、两轴可用、IMU 有效、目标新鲜、下行 mode=1、无手动覆盖、瞄准误差合格、摩擦轮就绪和拨弹轮在线均满足时，才接受视觉开火。[E6]

- 自瞄 `fire=1` 为持续开火许可，不是每包一发；频率由原拨弹状态机决定。
- 打符 `fire=2` 仅接受 `shoot_count=ack+1`；重复请求不重复执行，完成拨弹才更新 ack。
- `fire=0` 不启动新动作；已开始且仍有有效目标的一发可完成。停机、切模式、视觉超时或手动接管会取消未完成视觉动作。
- 切模式取消 pending、保留 ack；实际视觉代码用 `ack+1` 请求下一发。手动拨弹不推进打符 ack。
- 视觉拨弹堵转或总推进超过 1000 ms，取消请求并锁存 `vision_fault=1`，不自动反复尝试视觉射击。左上空闲再恢复工作模式，或总停机再使能，可建立新轮次清除故障；原手动卡弹反转策略保留。
- ack 到 255 后不接受回绕 0。清零前先停止视觉射击、左上空闲并 `off`，再 `vision reset`；与视觉侧协同重建会话，再 `vision resume`。不要在视觉仍拿旧计数时单边清零。

协议没有线上会话号。上述为电控的保守兼容策略；会话起点、重启清零及 255 回绕仍需视觉侧确认，不能据此声称双方已约定。[E1/E2]

切档/使能/USB 重连会作废本地旧接收状态并要求新帧；线上无模式轮次，仍不能绝对区分跨端在途旧包。上报以最新姿态为准，不批量补发离线历史。

## 6. 首次联调顺序

1. 清空弹丸，架空机构，右上 MID、左上 MID；烧录后先看 `rc`、`axis`、`shot`、`vision`。本次尚未烧录验证。
2. 核对右上实际改变 s0、左上改变 s1；原始 UP=1。关闭遥控，验证总使能撤销。
3. 右上保持 MID；开视觉串口，静止/左转/右转/抬头/低头核对姿态和符号。错误先改安装外参或符号，不靠 PID 反向补救。
4. 左上 MID，右上 UP；用右手摇杆检查两轴原方向、限位、停机拨杆。不要上电后立即给大角度。
5. 无弹状态左上 UP；核对视觉侧首包、AUTO_AIM 日志、目标角。动右手摇杆验证手动覆盖，居中后验证重获控制。
6. 停止视觉发送至少 100 ms，检查不再追旧目标且不再视觉拨弹；恢复后确认重新接管。左上 MID 停摩擦轮，右上 MID 停全部。
7. 无弹验证 `fire=0` 不发起、`fire=1` 受就绪/瞄准约束；再验证打符重复计数、完成确认、切档取消、超时和故障锁存。
8. 方向/时间/停机全通过后，再与视觉负责人确认弹速、射击计数含义及真实机械测试条件。

## 7. 离线验证与覆盖

PowerShell，从工程根目录运行：

```powershell
./Tests/run_vision_tests.ps1 -VisionSource C:/Users/13027/Desktop/robot_vision2026-main-79f0cb2b159112877e8fc4c3d5f4106fbaed535e
```

脚本使用已安装 WSL Ubuntu-20.04 的 g++，ASan/UBSan；关闭 leak 检测，因为模拟初始化队列与嵌入式生命周期一致、只创建不释放。每次运行保留临时二进制路径，不操作探针。

原生 GCC9 不支持 LibHT 所需 C++20 span，主机报文测试直接链接视觉原 `tools/crc.cpp`；真正 LibHT 由 ARM C++23 编译，并在 `Checksum.cpp` 静态交叉验证。不要把这说成原生运行了完整 LibHT 测试套件。

验证过程曾出现主机退出 139，未忽略该失败：ASan 日志显示初始化后进入信号循环。用不含控制代码的最小 `main` 对照，PIE 7/10 成功、非 PIE 10/10 成功；据此将主机测试改为 `-fno-pie -no-pie`，仍保留 ASan/UBSan，并用 `-fno-sanitize-recover=all` 让检查失败立即退出。MCU 编译选项不变。最小复现保存在上述备份同级 `sanitizer_smoke.cpp`；这是本机 WSL/GCC9 组合的兼容性证据，不是算法缺陷已被隐藏的理由。

| 项目 | 验证证据 | 范围/限制 |
| --- | --- | --- |
| SP 报文 | E3 `Modules/VisionLink/tests/protocol_test.cpp` | 官方样例、视觉 CRC、错字节/删字节/半包粘包、10000 组往返、过期与计数 |
| 遥控和仲裁 | E4 `Tests/test_vision_frame.cpp` | 160 组拨杆/模式、128 组仲裁；物理控件待实测 |
| 姿态转换 | E5 同上 | 四元数方向、安装旋转、跨 π、pitch/gyro、非法姿态；不是实车安装标定 |
| 发射状态机 | E6 `Tests/vision_host/shot_test.cpp` | 使用实际 Shot 成员函数；完成确认、重复/取消、手动优先、主停机、超时故障；IO 为模拟 |
| ARM 固件 | E7 Debug/Release 构建 | 真实 USB/HAL 分支编译链接；不是 USB 物理枚举 |
| CRC 来源 | E8 `Middlewares/Third_Party/LibHT/README.md` | Utility/Crc 原样本地导入；既有模块/LibXR 保持原文件 |
| SMC 回归 | E9 `Tests/test_smc.cpp` | 原/现纯计算 100000 随机 + 15 边界逐值一致；不是整机运动一致性保证 |
| 视觉模式回归 | E2 原视觉 `tests/standard_mode_test.cpp` | 直接编译运行其独立模式转换测试，不需要相机依赖；不代替完整视觉工程测试 |

原工程使用 VS Code 已配置的 Cube CMake 4.3.1 / GNU 14.3.1；本机还有另一套 CLT 13.3.1。不要对同一 build 目录混用，两套 CMake 缓存曾导致 `no known features for CXX compiler`；使用原 Cube 工具链配置可正常通过。下列命令按现有安装路径：

```powershell
$bundles='C:/Users/13027/AppData/Local/stm32cube/bundles'
$env:PATH=$bundles+'/gnu-tools-for-stm32/14.3.1+st.2/bin;'+$bundles+'/ninja/1.13.2+st.1/bin;'+$env:PATH
$cmake=$bundles+'/cmake/4.3.1+st.1/bin/cmake.exe'
& $cmake --preset Debug
& $cmake --build --preset Debug --parallel 4
& $cmake --preset Release
& $cmake --build --preset Release --parallel 4
```

当前环境无可直接调用的 xrobot 生成命令，因此 `xrobot.yaml` 与 `xrobot_main.hpp` 同步维护，并以编译核验实例参数。后续重新生成时应再次确认 VisionLink 实例和 vision_uart 别名。

原工程路径实际构建结果（Cube CMake 4.3.1 / GNU 14.3.1）：

| 配置 | 链接 RAM | 链接 FLASH | ELF SHA256 |
| --- | --- | --- | --- |
| Debug | 65776 B | 192328 B | `8F111B7A6383850A45CEC96A61182E29F15335A95D8BA0FB4F970B9A00D8E318` |
| Release | 65744 B | 152044 B | `47ADB085E27A4EEFF0C8CFCC7B59C2EEA9322E01953D01C8009C05710C55A833` |

这些是静态链接占用，包含预留 FreeRTOS heap，不是运行时空闲堆或线程栈的测量。新主机回归五项均通过，但尚无板端运行记录。

### 证据源与未覆盖项

- E1：`C:/Users/13027/Desktop/步兵电控通信对接.md`，协议和双方待确认事项。
- E2：用户 `robot_vision2026-main-79f0cb2b159112877e8fc4c3d5f4106fbaed535e` 下 `io/gimbal/gimbal.hpp/.cpp`、`tasks/auto_buff/buff_aimer.cpp`、`src/standard_mpc.cpp`。
- E3—E9：上表源码、测试及实际构建输出；本次修改逐文件见 `2026-10-19_vision-files.csv`。
- [T] 未执行：烧录、USB 物理连接/吞吐、真实遥控开关、IMU 安装标定、实机跟踪、真弹计数和命中验证、运行时堆/线程栈余量测试。原因：本次只做代码集成和离线验证，没有发起硬件操作。

## 8. 改动记录与回退

BF-VISION-001：阻止无效/过期/断线旧视觉目标继续驱动。对应 Protocol、VisionLink 和 driver/vision；验证 E3/E4，线上跨端在途旧包仍有协议限制。

BF-VISION-002：防止重复打符请求重复发射、未完成动作提前确认。对应 ShotSession、shot_task；验证 E3/E6，实际机械是否出弹仍未验证。

RC-ENABLE-001：按用户新要求把右上 s0 改总使能，左上 s1 默认空闲/自瞄；不是原功能无变化的重构。对应 vision_input、vision、gimbal_task；验证 E4/E6，待用户实机验收。

未创建 Git 提交或标签，未获得实机验收。改前 User/Tests 和原 ELF 备份位于 `C:/Users/13027/Desktop/infantry/tmp/vision_integration_20261019/before`。回退只恢复清单中的原有文件，移走本次新增文件，再重新构建；不要覆盖用户后生成的 Core、Drivers、IOC、cmake 或其他既有修改。旧 ELF 属集成前产物，不等于已验证可用于当前硬件。

## 9. 整链路复核结果

### 已接通的源码路径

1. `freertos.c` 调 `boot_start`；常驻 boot 线程拥有 app_main 硬件对象，避免返回后硬件容器悬空。
2. USART3 PC11，100000 / 8E1；STM32 HAL 的 9 位字长包含校验位，与 LibXR 8 个数据位一致。循环 DMA 和 IRQ 均存在。
3. RemoteControl<DT7> 发布 `/remote`；云台与 shot 各自通过队列订阅，默认右上 s0 总使能、左上 s1 视觉选择。
4. BMI088 gyro/accl topic 与 ImuInit 订阅一致；控制线程解算、保存 q，VisionFrame 转换枪管参考并连续化 yaw。
5. USB OTG FS IRQ 调 HAL PCD，独立 CDC 驱动注册 vision_uart；VisionLink 解码 CRC 后提供快照，手动摇杆优先于视觉。
6. yaw SMC / pitch PID 输出 Nm，Axis 发布 `/yaw/cmd`、`/pitch/cmd`，DJIMotor 换算大端电流计数，CanManager 按 1 ms 聚合 CAN1。
7. CAN 接收解码后发布 `/yaw/fb`、`/pitch/fb`，Axis 队列消费反馈，完成闭环。两轴反馈超时或过温时各自归零输出，视觉接管要求两轴均就绪。

CAN 标识核对：yaw GM6020 ID1 反馈 0x205、pitch ID3 反馈 0x207；两者使用电流控制组 0x1FE，分别占字节 0..1 和 4..5。摩擦轮 ID1/2 和拨弹 ID4 反馈 0x201/202/204，发送组 0x200，和云台无槽位冲突。GM6020 必须确实处于电流控制模式。[E10]

### 需要先补齐的项目

**E10 / P1：CAN1 TX/SCE NVIC 缺项。[V]** `Core/Src/can.c:124` 仅使能 RX0/RX1；`stm32f4xx_it.c` 无 TX/SCE 处理函数。实际 Debug ELF 符号：

```text
080083a0 T CAN1_RX0_IRQHandler
080083b0 T CAN1_RX1_IRQHandler
080086a0 W CAN1_SCE_IRQHandler
080086a0 W CAN1_TX_IRQHandler
080086a0 T Default_Handler
```

本地 `Middlewares/Third_Party/LibXR/driver/st/stm32_can.cpp:134` 已启用错误和 TX mailbox 通知；通知还需要 NVIC 和真实 ISR。TX 完成回调会继续服务发送队列，SCE 负责状态变化/错误通知（warning、passive、bus-off）。正常周期 AddMessage 或 RX ISR 可能顺带推进发送/处理标志，因此不能推断“少中断必然完全不动”；但它不是完整可靠的发送/错误链路。CanManager 还有 GetErrorState 轮询，SCE 也不是硬件自动 bus-off 恢复的开关。

需用户在 CubeMX `CAN1 > NVIC Settings` 打开 `CAN1 TX interrupt`、`CAN1 SCE interrupt`，抢占优先级均 5、子优先级 0，保留已有 RX0/RX1，再生成。应生成两个 ISR，各调用 `HAL_CAN_IRQHandler(&hcan1)`；不要重复实现 LibXR 已提供的 HAL_CAN_ErrorCallback。当前业务不用 CAN2，未来使用时再同样配置。

官方源码：[ST CAN HAL](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/blob/master/Src/stm32f4xx_hal_can.c)、[STM32F407 中断号](https://github.com/STMicroelectronics/cmsis-device-f4/blob/master/Include/stm32f407xx.h)。本轮只检查，未代替用户改 CubeMX 文件。

**E11 / P1：持续坏字节可能让旧遥控状态“在线”。[V/H]** `Modules/RemoteControl/Details/DT7/DT7.cpp` 在无效候选时返回上次 rc_ctrl_；`RemoteControl.hpp:136` 解码线程不区分本批是否产生有效帧，仍在第 147 行发布 GetProcessedData。`User/driver/rc.hpp:73` 只要收到 topic 就更新 last_rx_。因此没有新有效帧但仍持续有坏字节时，可能续期旧使能/旧摇杆。这不是“完全无字节断线”的路径；后者仍按 100 ms 超时。需要模块提供有效帧成功标志/计数/时间，且仅在新有效帧时发布或续期。尚未修改既有模块，未执行此噪声故障注入。

**E12 / P2：在线调参仍有跨线程直接写。[V]** `User/driver/debug.cpp:200` 从终端任务直接 SetSpeedPidParam/SetPositionPidParam，同时控制任务计算 PID；health.cpp:60 也会直接 DisableAll。应由控制线程消费参数/停机请求，或者建立明确同步和一致诊断快照；新 vision 快照使用 Mutex，并不等于旧 Axis/debug/health 全部消除了数据竞争。未在本轮检查中扩展修改。

**E13 / P2：set 帮助文本与字段解析不符。[V]** `debug.cpp:181` 非位置字段不去掉 k，但后续只比较 p/i/d；因此帮助写 kp/ki/kd，实际当前接受 p/i/d。位置 pp/pi/pd 匹配。调 yaw SMC 也不应把位置 PID 参数当成滑模参数。此为原有终端问题，已记录，未改。

### 看门狗与测试文件

看门狗复核：`InitWatchdog` 调 Stop 只关闭 LibXR auto_feed_，STM32 IWDG 硬件没有被关闭；`Watchdog::TaskFun` 检查该标志，因此 app_main 的自动定时器不会绕过 health 闸门喂狗。health 按 100 ms 控制心跳决定是否喂狗，配置硬件溢出约 512 ms；尚未实测复位时序。

`Tests/`、`Modules/VisionLink/tests/`、`LibHT/Utility/Crc/tests/` 不在当前固件源列表里；可以从交付副本移走，不影响现有固件构建/运行，但会失去回归测试和复测脚本。不是所谓测试线程，也不占 MCU 的 RAM/FLASH。本轮未删除。不要把整个 `LibHT/Utility/Crc` 一起删除，运行时代码依赖其 include 和 CMake。

USB 上行实际发送 q(wxyz)，同时还发送 yaw/pitch 及角速度；RTT 中原来的 roll,pitch,yaw CSV 则继续用于观测，两条输出不是同一格式。

结论：[V] 协议字节格式和源码主路径已核对、Debug/Release 编译通过；[T] CAN 中断配置、上述故障路径和实机参考标定尚未闭环，不能称整车链路已验收通过。

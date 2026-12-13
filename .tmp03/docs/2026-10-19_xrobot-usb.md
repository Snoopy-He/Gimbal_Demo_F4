# 固定版本 XRobot / USB 装配

仅修改 INFANTRY01 的生成配置、硬件装配和生成工具；不升级 LibXR，不改变遥控映射、控制参数、视觉报文或发射逻辑，不自动烧录。

## 当前接入方式

CubeMX 生成 PCD 外设和中断，不会自动得到可供 XRobot 模块使用的串口对象。工程使用现有 LibXR 的两层对象：[E1]

- `STM32USBDeviceOtgFS`：操作 USB OTG FS 硬件和端点。
- `USB::CDCUart`：把 CDC 数据流适配为 `LibXR::UART`。

它们仍由 `User/driver/usb_cdc.cpp` 独立封装；自定义 CDC 子类保留 DTR 和解绑轮次检测，防止断线后沿用旧指令。板级 `app_main.cpp` 的 User Code 3 调用 InitUsbCdc，注册 UART 别名 `vision_uart`。随后启动云台任务，XRobot 再创建 VisionLink 并按同一别名查找串口。视觉驱动不再承担 USB 硬件初始化。

初始化顺序：[E1/E3]

```text
CubeMX HAL/PCD → 常驻 boot/app_main → LibXR 硬件容器
→ RTT 端口绑定与终端注册 → LibXR USB CDC 注册
→ StartGimbal → XRobot 模块实例 → VisionLink 收发
```

USB 只用于视觉二进制通信，调试终端/日志仍走 RTT；不会把 roll,pitch,yaw 文本混入 SP 报文。

## 为什么配置里 enable 是 false

`User/libxr_config.yaml` 的 `USB.usb_otg_fs.enable: false` **只禁止生成器再创建一个默认 CDC 对象，不关闭 CubeMX USB 外设，也不关闭自定义 LibXR USB 驱动**。如果同时启用默认生成和独立驱动，会重复占用同一个 PCD 控制器。[E1/E3]

`terminal_source: ''` 同理：不生成 USART1 终端，RTT Terminal 在用户保留区显式创建。RamFS 和 Terminal 也由该保留区注册，不在自动生成硬件列表里保留悬空别名。

USB 端点、FIFO、VID/PID 等实际参数仍以 `User/driver/usb_cdc.cpp` 为准；此处没有放入不生效的默认生成参数。`User/xrobot.yaml` 的 VisionLink 参数是 `vision_uart`、100 ms 命令超时、10 ms 状态周期，真实执行 xrobot_gen_main 后生成模块实例，不是只手改头文件。

## 重新生成，不升级框架

本机已存在匹配工具，无需安装：[E2]

| 项目 | 固定值 |
| --- | --- |
| C++ LibXR 提交 | `2541024d50f9bc7af473701a774cfb5ca474f96b` |
| Python 代码生成器 libxr | `5.2.4` |
| Python XRobot 工具 | `0.3.1` |
| 本机 Python | `C:/Users/13027/AppData/Local/Programs/Python/Python311/python.exe` |

从工程根目录执行：

```powershell
./tools/regenerate.ps1
```

只检查现有装配和固定依赖：

```powershell
./tools/regenerate.ps1 -VerifyOnly
```

其他电脑可指定已安装同版本工具的 Python：

```powershell
./tools/regenerate.ps1 -PythonPath C:/Users/13027/AppData/Local/Programs/Python/Python311/python.exe
```

脚本依次调用 `xr_parse_ioc`、`xr_gen_code_stm32 --xrobot`、`xrobot_gen_main`；不运行 `xr_cubemx_cfg`、setup/init、pip、git fetch/pull/checkout 或模块下载。版本不符直接停止，不自动安装；本进程关闭版本查询并拒绝网络请求。[E3]

`tools/framework.lock.json` 对 LibXR 2290 文件、Modules 49 文件、LibHT 11 文件作整树内容哈希校验，生成前后均校验，共 2350 文件。`.git` 元数据不参与哈希。新增/修改模块或依赖后需要先审查，再显式维护锁文件；脚本不自动认可新版本。`--verify-only` 不生成文件。[E2]

生成保留 User Code 1/2/3，失败会恢复本次生成输出的旧内容。连续生成的输出需字节级稳定；不要把 USB 初始化、RTT 绑定或 StartGimbal 移到会被覆盖的自动生成区。保留常驻 boot/app_main，当前版本的其他硬件对象仍在该栈上。

## CAN 中断与后续操作

用户本轮生成的 CAN1 TX、SCE 与 RX0/RX1 均为优先级 5/0，TX/SCE 处理函数均调用 `HAL_CAN_IRQHandler(&hcan1)`；已补齐上份报告中的这项缺口。[E4]

以后修改 CubeMX：先只生成 HAL，再执行上述固定版本脚本，最后用 VS Code 的原有 Build Debug 任务编译。不要叠加 ST USB_DEVICE / USBX 栈。CAN2 本轮没有新增业务；不修改它的中断配置。

旧报告 `2026-10-19_vision-integration.md` 中“本机生成工具不可用”和“CAN1 TX/SCE 缺项”描述的是前一阶段；本报告更新这两项，不表示其余待办全部消失。

## 验证证据与边界

| 证据 | 结论 | 路径 |
| --- | --- | --- |
| E1 | [V] 现有 LibXR USB 抽象、UART 别名和初始化顺序已接入 | `User/driver/usb_cdc.cpp`、`User/app_main.cpp`、`User/xrobot.yaml` |
| E2 | [V] 源码内容固定，工具版本未升级 | `tools/framework.lock.json`、`tools/requirements.txt`、实际 verify 输出 |
| E3 | [V] 真实生成与保留区检查通过，连续两次输出稳定 | `tools/regenerate.py/.ps1`、`.config.yaml`、`User/libxr_config.yaml`、`User/xrobot_main.hpp` |
| E4 | [V] 用户生成的 CAN1 NVIC/ISR 代码齐全 | `Core/Src/can.c`、`Core/Src/stm32f4xx_it.c`、IOC |
| E5 | [V] 主机协议、姿态/遥控、Shot、SMC 和视觉原模式回归均通过 | `Tests/run_vision_tests.ps1` 的实际输出；IO 为模拟，不是实机 |
| E6 | [V] 暂存副本 Debug/Release 均编译链接通过 | Cube CMake 4.3.1 / GNU 14.3.1 实际构建，未改工具链或 C++ 框架 |

本次使用文档技能将可执行命令、版本边界和 enable=false 的实际含义集中在此，避免把“禁用默认生成”误解成“USB 未启用”。缺少的可选文档技能索引不影响纯文本说明，无需安装工具。

[T] 未执行：烧录、USB 实际枚举、视觉机互联、实机电机/发射动作、运行时线程栈/空闲堆测试。IMU 安装外参仍是假定同向，弹速仍未测量。此前发现的 RemoteControl 坏帧续期和旧调参跨线程写入问题未在本次修改模块。

BF-USB-INIT-001：把 USB 硬件初始化从视觉适配移入板级用户保留区；关闭默认 CDC/USART 终端生成，避免重生成后重复 USB 或覆盖 RTT。验证为 E1/E3；实际硬件仍待验。没有 Git 提交或多人签名。

修改前备份：`C:/Users/13027/Desktop/infantry/tmp/xrobot_usb_20261019/before`。完整新增/修改路径见 `2026-10-19_xrobot-usb-files.csv`；回退仅恢复该清单中的旧文件，移走新增工具/文档，不覆盖用户的 Core、Drivers 或 IOC。本次重建的 ELF 属生成产物，不等于已经烧录。

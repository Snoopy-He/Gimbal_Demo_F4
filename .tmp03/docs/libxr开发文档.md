# LibXR / XRobot 开发文档

> 面向 RoboMaster 步兵机器人 · 工程 `C:\Users\13027\Desktop\RM\INFANTRY01`
> MCU：STM32F407IGH6（1MB Flash / 128KB RAM + 64KB CCMRAM）· 系统：FreeRTOS · 构建：CMake + Ninja + arm-none-eabi-gcc 13.3.1
> 编写依据：LibXR 源码逐类核对（`Middlewares/Third_Party/LibXR`）+ 官方文档 xrobot.work 全站抓取（90+ 页）
> 版本口径：以本工程 submodule 内实际代码为准，非文档描述
>
> **⚠️ 本工程当前状态：CodeGenerator 刚跑完生成的空白脚手架。**
> `User/` 下只有生成物（`app_main.cpp` / `app_main.h` / `flash_map.hpp` / `libxr_config.yaml`）和一个空壳 `CANIO.cpp`；**尚未写任何业务代码**。
> 所以本文档的定位是「**从这里开始**」：先讲清脚手架给了你什么、LibXR 怎么想，再给可以直接抄的第一版代码。
> 文中不存在"你的代码有问题"这类判断——所有涉及现状的地方都是"**下一步该做什么**"。

---

## 0. 这份文档怎么用

| 你想做的事 | 看哪节 |
|---|---|
| **先让板子跑起来（第一次上电）** | **第 2.3 节** |
| 搞清楚 LibXR 到底是什么、为什么这么设计 | 第 1 节 |
| 搞清楚 `INFANTRY01` 现在有哪些文件、哪些能改 | 第 2 节 |
| 写出"不像 C 的 C++ 嵌入式代码" | 第 3 节（**必读**，决定你后面所有代码的形状） |
| 查某个类/方法的签名 | 第 4 节 |
| 加一个外设 / 写一个模块 | 第 5 节 |
| **直接抄能跑的步兵代码** | **第 6 节** |
| 把旧 `25_OmniInfantry` 的思路搬过来 | 第 7 节 |
| 避免踩坑 | 第 8 节 |
| 想看更细的原文（含官方逐字代码块） | 第 9 节的索引 |

**推荐的开发推进顺序**：

```
第 1 步  把脚手架接上电，跑通"空 app_main + 串口打印"        → 2.3
第 2 步  接上 Terminal + Logger，之后调试有抓手              → 5.3
第 3 步  打通一路 CAN：先收电机反馈（回调只搬运 + 队列）      → 6.1
第 4 步  打通发送：让电机真的转起来                          → 6.2 + 6.3
第 5 步  把这一路做成"轴"对象（电机 + PID + 在线检测）        → 6.3
第 6 步  复制到 yaw / pitch / 摩擦轮 / 拨弹轮                  → 6.3
第 7 步  板间通信 + 参数掉电保存 + 在线调参                    → 6.6 / 6.7 / 6.8
第 8 步  控制环优先级、看门狗、总线诊断                        → 6.9 / 6.10 / 6.1
```

---

## 1. LibXR 是什么

### 1.1 三个包的分工

LibXR 不是一个"库"，而是一套**三层工具链**：

| 包 | 语言 | 作用 | 你要不要直接打交道 |
|---|---|---|---|
| **LibXR** | C++20 | 跨平台嵌入式框架：OS 封装、无锁数据结构、通信中间件（Topic/Packet/Logger/Terminal/Database/RamFS）、外设驱动抽象、数学工具 | **主要工作在这一层** |
| **CodeGenerator**（命令行 `libxr`） | Python | 读 CubeMX 的 `.ioc` → 生成 C++ 外设初始化代码（`User/app_main.cpp`）、`flash_map.hpp`、CMake 集成 | 每次改外设跑一次 |
| **XRobot** | Python | 软件包/软件源/依赖管理、模块参数管理、主函数生成（`User/xrobot_main.hpp`） | 用模块化开发时才用 |

源码树结构（本工程 submodule 内）：

```
LibXR/
├── src/            ← 平台无关：core / driver 抽象 / middleware / structure / system 封装 / utils
├── system/         ← OS 后端实现：freertos / linux / threadx / none / webasm / webots
├── driver/         ← 平台驱动实现：st / ch / esp / hpm / mspm0 / linux / webots / webasm
├── lib/Eigen/      ← 内置 Eigen 3.4.90（可被 LIBXR_NO_EIGEN 关掉）
├── test/           ← 主机端单元测试（Linux 上跑）
└── CMakeLists.txt
```

关键 CMake 选项：

| 选项 | 本工程取值 | 说明 |
|---|---|---|
| `LIBXR_SYSTEM` | `FreeRTOS` | 选 `system/` 下哪个后端 |
| `LIBXR_DRIVER` | `st` | 选 `driver/` 下哪个后端 |
| `LIBXR_NO_EIGEN` | 未设 | 设 `True` 则 `Transform`/`Inertia`/`Kinematic` 整个不参与编译 |
| `LIBXR_DEFAULT_SCALAR` | 未设（= `double`） | 可设 `float`（建议！F4 没 FPU 双精度，用 float 性能差距巨大） |
| `XROBOT_MODULES_DIR` | `${SRC}/Modules` | XRobot 模块目录（**本工程尚未创建**） |
| `LIBXR_TEST_BUILD` | 未设 | Linux host 上跑 `ctest` |

> ⚠️ **本工程建议加 `-DLIBXR_DEFAULT_SCALAR=float`**：`Transform`/`Inertia`/`Kinematic`/`PID` 默认标量是 `double`，而 STM32F407 的 FPU 只支持单精度，用 `double` 会走软件浮点，云台解算上会成倍变慢。

### 1.2 六条设计思想（决定你的代码长什么样）

这六条来自官方 `design concept`，**它们不是风格偏好，而是接口形状的来源**：

1. **无锁数据结构 + ISR 驱动的数据流**
   敏感路径（串口/USB/DMA/CAN）不依赖 mutex、不依赖阻塞式 OS 队列、不依赖长临界区。
   做法是：预分配缓冲 + 环形队列 + 双缓冲 + 明确的状态流转。**中断负责交接，线程负责展开。**

2. **运行期不做内存分配**
   `malloc/new` 本身没问题，问题是**在热路径/ISR/高频回调里申请**。
   LibXR 的约定：**所有需要堆分配的对象只在初始化时构造一次，永不析构**。

3. **一切回调/中断必须无阻塞**
   "无阻塞" ≠ "什么都不做"。允许：缓冲切换、数据搬运、端点 rearm、状态推进。
   禁止：等待、睡眠、锁竞争、堆分配、大段业务逻辑。

4. **上下文（thread / ISR）必须显式传递**
   所以你到处会看到 `bool in_isr` 参数，以及"普通接口 / callback-safe 接口"成对出现。
   **别把 `BLOCK`（阻塞等待）放进 ISR —— 这是硬错误。**

5. **任何 I/O 操作必须绑定确定的完成行为**
   这就是 `Operation` 模型：发起 I/O 时就把"完成后怎么办"绑进去（回调 / 阻塞 / 轮询 / 忽略）。

6. **接口中不出现平台相关类型**
   公共接口只说"这是一条 UART""这里需要一个完成行为"，不暴露 `UART_HandleTypeDef`、`TaskHandle_t`。

### 1.3 平台与外设支持（STM32 部分）

| 外设 | STM32 F4 | 备注 |
|---|---|---|
| GPIO / UART / SPI / I2C / CAN / PWM / TIM / ADC / DAC / FLASH / IWDG / POWER | ✅ | 本工程用到的全支持 |
| CAN FD | ✅（需 `FDCAN` 外设，F407 无） | |
| USB Device（XRUSB） | ✅ DevFs / OtgFS / OtgHS 三条路径 | **F407 = OtgFS** |
| USB Host | ❌ 官方无稳定公开栈 | 想接 USB 摄像头/视觉模块没有官方支持 |

---

## 2. INFANTRY01 工程骨架

### 2.1 目录与文件职责

```
INFANTRY01/
├── .config.yaml                  ← 【生成物】.ioc 解析出的中间表示，别手改
├── INFANTRY01.ioc                ← 【手改】CubeMX 工程文件
├── CMakeLists.txt                ← 【半生成】根构建，末尾 include cmake/LibXR.CMake
├── CMakePresets.json             ← 【半生成】Debug/Release preset + 工具链文件
├── STM32F407xx_FLASH.ld          ← 【手改】链接脚本（改 Flash 分区时动它）
├── startup_stm32f407xx.s
├── cmake/
│   ├── gcc-arm-none-eabi.cmake   ← 工具链（当前使用）
│   ├── starm-clang.cmake         ← 另一套工具链（clang，未启用）
│   ├── LibXR.CMake               ← 【生成物】LibXR 集成，定义了 LIBXR_SYSTEM/DRIVER
│   └── stm32cubemx/CMakeLists.txt← 【生成物】CubeMX 源文件清单 + FreeRTOS 库
├── Core/                         ← 【生成物】CubeMX 生成（内含 USER CODE 区）
│   ├── Src/main.c                ← main()：HAL_Init → MX_*_Init → MX_FREERTOS_Init → osKernelStart
│   ├── Src/freertos.c            ← StartDefaultTask（osPriorityNormal，栈 128）
│   ├── Src/can.c dma.c gpio.c iwdg.c usart.c stm32f4xx_it.c ...
│   └── Inc/
├── Drivers/                      ← 【生成物】HAL + CMSIS
├── Middlewares/Third_Party/
│   ├── FreeRTOS/                 ← CubeMX 侧 FreeRTOS（含 CMSIS_RTOS v1）
│   └── LibXR/                    ← submodule（gitee.com/jiu-xiao/libxr）
├── User/                         ← 【你的主战场】
│   ├── app_main.cpp              ← 【生成物】LibXR 外设构造 + 三对 User Code 区
│   ├── app_main.h                ← 【生成物】
│   ├── flash_map.hpp             ← 【生成物】Flash 扇区表
│   ├── libxr_config.yaml         ← 【手改后可生成】外设参数（buffer/queue size...）
│   ├── CANIO.cpp / CANIO.hpp     ← 【手写】你自己起的模块（空壳）
│   └── (xrobot.yaml / xrobot_main.hpp  ← 用了 XRobot 才会出现)
└── Modules/                      ← 【尚未创建】XRobot 模块仓库目录
```

**当前状态速览**（全部是脚手架，没有业务代码）：

| 项 | 现状 |
|---|---|
| 已配置外设（`.ioc` / `.config.yaml`） | USART6（异步 + DMA RX/TX）、CAN1、CAN2（各 1 Mbps，BS1 9TQ / BS2 4TQ，ABOM 开）、IWDG（使能）、时基 TIM10 |
| 生成的外设对象（`app_main.cpp`） | `STM32TimerTimebase timebase(&htim10)`、`STM32PowerManager`、`STM32UART usart6`（rx/tx 各 128B，tx 队列 5）、`STM32CAN can1/can2`（队列 5）、`STM32Watchdog iwdg(1000ms/250ms)` + 喂狗定时任务 |
| 业务代码 | **零**。`User/CANIO.cpp` 只有空的 `canio_main(){}` |
| 入口接线 | **未接线**（见 2.3） |
| XRobot 模块目录 | 未创建（`XROBOT_MODULES_DIR` 已指向 `${SRC}/Modules`） |
| 编译验证 | 本轮尝试编译时卡在 cmake configure（LibXR + Eigen + HAL 体量大），**尚未确认可编译**，建议你本地先跑一次 │

**"生成物 vs 手写"边界（最关键的一张表）**：

| 文件/位置 | 重新生成会被覆盖吗 | 该怎么办 |
|---|---|---|
| `User/app_main.cpp` 里的 `/* User Code Begin/End 1/2/3 */` | **不会** | 业务代码写这里 |
| `User/app_main.cpp` 其余部分、`app_main.h`、`flash_map.hpp` | **会** | 不要手改 |
| `User/libxr_config.yaml` | 不会（是让你改的） | 改完**必须重跑生成命令**才生效 |
| `.config.yaml` | **会**（由 `.ioc` 重解析） | 要改就改 `.ioc` |
| `cmake/LibXR.CMake`、根 `CMakeLists.txt` | 会被增改 | 只做文档允许的修补 |
| `Core/**`（USER CODE 区以外） | **会** | 只在 USER CODE 区内写 |
| `User/CANIO.*` 等自己建的文件 | 不会 | 放心写 |
| `Middlewares/Third_Party/LibXR` | submodule 更新 | 不要在这里提交改动 |

### 2.2 构建与工具链

OpenOCD 不在 PATH 但**已安装**：`D:\xpack-openocd-0.12.0-7\bin\openocd.exe`（`launch.json` 的 cortex-debug 正指向它），烧录调试可直接用。

命令行构建：

```powershell
# 配置（Debug）
cmake -S . -B build/Debug -G Ninja `
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake `
  -DCMAKE_BUILD_TYPE=Debug
# 编译
cmake --build build/Debug
```

VS Code：装了 ST 官方套件（`stmicroelectronics.stm32-vscode-extension` 等 17 个）；**未装 `XRobot.xrobot` 扩展**（它只是 CodeGenerator/XRobot 的 GUI 外壳，命令行走通就不需要它），`.clangd` 已指向 `build/Debug` 作为 `compile_commands.json` 来源。
`cmake/LibXR.CMake` 里的优化策略：**Debug 下 LibXR / HAL / FreeRTOS 用 `-O2`，User 与 XRobot 模块用 `-Og`**，所以 Debug 构建性能不会不可用。

### 2.3 第一步：把脚手架接上电

> **先说明一件事**：CodeGenerator 只负责**生成**外设初始化代码，它**不会替你接线**——把 `app_main()` 挂到调度器上是开发者自己的事。所以打开工程看到 `app_main()` 定义了却没有调用点，**这是脚手架的默认状态，不是错误**。

实测当前调用链：
```
Core/Src/main.c:101   canio_main();          ← USER CODE BEGIN 2 里，只有你自己写的函数
Core/Src/freertos.c:121  StartDefaultTask()  ← USER CODE 区是空的
```
全工程 grep `app_main` 只有定义（`User/app_main.cpp:39`）和声明（`app_main.h:5`），**还没有调用点**。

也就是说：`app_main.cpp` 里的 `timebase / power_manager / usart6 / can1 / can2 / iwdg` 这些 LibXR 对象**目前都还没被构造**——CAN 还没配过滤器、UART 还没开 DMA 接收、看门狗还没喂。**把这一环接上，就是你的第一个开发动作。**

**做法（官方要求：FreeRTOS 下在任务入口调用，且 `app_main()` 永不返回）：**

```cpp
/* Core/Src/freertos.c → USER CODE BEGIN StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  app_main();          /* ← LibXR 的一切都在这里面，永不返回 */
  for(;;) { osDelay(1); }
}
/* USER CODE END StartDefaultTask */
```
并在 `freertos.c` 顶部 include：`/* USER CODE BEGIN Includes */ #include "app_main.h" /* USER CODE END Includes */`

**第二步：把 `defaultTask` 的栈调大**

```c
Core/Src/freertos.c:105  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
```
这是 CubeMX 默认值 `128`。LibXR 的 `app_main()` 里会创建线程、`Timer` 管理线程、做格式化输出，官方文档明确要求"**FreeRTOS 下要把 CubeMX 初始线程栈调大**"。建议改到 **2048 ~ 4096**（CubeMX 里 `FreeRTOS → Tasks → defaultTask → Stack Size`，或直接改这一行）。

**第三步：确定入口的层级（你现在把 `canio_main()` 放在了哪里）**

你目前是在 `main.c:101` 的 `USER CODE BEGIN 2` 里调 `canio_main()`，它的位置在 **`MX_FREERTOS_Init()` 与 `osKernelStart()` 之前**，也就是**调度器还没启动**。两种放法各有适用面：

| 放法 | 位置 | 能用什么 | 不能用什么 |
|---|---|---|---|
| **调度器之前** | `main.c` 的 `USER CODE BEGIN 2` | 纯 HAL 初始化、寄存器配置、静态赋值、忙等 | **不能用** `Thread::Sleep` / `Semaphore::Wait` / `Timer::CreateTask` / `Topic::Publish` 等需要调度器的接口 |
| **调度器之后**（推荐作为主入口） | `freertos.c` 的 `USER CODE BEGIN StartDefaultTask` | LibXR 全部能力 | — |

我的建议是**两级入口**，各管各的：

```c
/* Core/Src/main.c → USER CODE BEGIN 2 ：只放"必须在调度器之前"的初始化 */
/* 例如：外设的 ExtraInit、Flash 参数预读、需要在中断使能前完成的配置 */
```
```cpp
/* Core/Src/freertos.c → USER CODE BEGIN StartDefaultTask ：主入口 */
void StartDefaultTask(void const * argument)
{
  app_main();                 /* 外设构造 + 业务线程创建，永不返回 */
  for (;;) { osDelay(1); }
}
```
这样 `canio_main()` 这类自己的模块初始化，建议改成"由 `app_main()` 在 User Code 区调用"，全工程保持**唯一的入口链**，以后加线程/信号量不用再挪代码。

### 2.4 最小可验证版本（复制粘贴即可，建议第一个动作就做这个）

目标：**上电后从 USART6 看到一行心跳打印**，证明 "CodeGenerator 生成物 + LibXR + FreeRTOS + 工具链" 这条链是通的。

**改动 1 —— `Core/Src/freertos.c`（两处）**

```c
/* USER CODE BEGIN Includes */
#include "app_main.h"
/* USER CODE END Includes */

/* USER CODE BEGIN RTOS_THREADS */          /* 或直接改下面这一行的 128 */
/* USER CODE END RTOS_THREADS */

/* 把这一行的栈深 128 改成 2048 */
osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 2048);

/* USER CODE BEGIN StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  app_main();                 /* 永不返回 */
  for (;;) { osDelay(1); }
}
/* USER CODE END StartDefaultTask */
```

**改动 2 —— `User/app_main.cpp` 的 `User Code Begin 2` 区**

```cpp
/* User Code Begin 2 */

/* 把 LibXR 的标准输出绑到 USART6 —— 之后 STDIO::Printf 和 XR_LOG_* 都从这里出 */
LibXR::STDIO::write_ = &usart6.write_port_;

/* 一个 1 秒周期的心跳任务，证明调度器 + 软定时器都在工作
   注意签名顺序：CreateTask(函数, 参数, 周期ms)，且必须 Add + Start 才会跑 */
static uint32_t heartbeat = 0;
auto hb = LibXR::Timer::CreateTask(
    +[](uint32_t* cnt) {
      (*cnt)++;
      LibXR::STDIO::Printf<"[boot] alive=%u\r\n">(static_cast<unsigned>(*cnt));
    },
    &heartbeat, 1000);
LibXR::Timer::Add(hb);
LibXR::Timer::Start(hb);

/* User Code End 2 */
```

**改动 3 —— 确认看门狗不会把你踢掉**

`app_main.cpp` 里已经生成了看门狗喂狗逻辑：
```cpp
STM32Watchdog iwdg(&hiwdg, 1000, 250);
iwdg.Feed();
auto iwdg_task = Timer::CreateTask(iwdg.TaskFun, reinterpret_cast<LibXR::Watchdog*>(&iwdg), 250);
Timer::Add(iwdg_task);  Timer::Start(iwdg_task);
```
另外提醒：**CubeMX 的 `MX_IWDG_Init()` 一被调用看门狗就打开了，而且除复位外无法关闭**（`Core/Src/main.c:98` 现在就在调它）。所以要么保持上面的喂狗任务，要么去 CubeMX 的 `Project Manager → Advanced Settings` 关掉 `MX_IWDG_Init` 的生成。

**预期现象**：串口（USART6，你配置的波特率）每秒一行 `[boot] alive=N`。

**看到心跳之后，再回头做第 5.3 节的 Terminal**，后面调 CAN 就有交互手段了。

---

## 3. 核心心智模型

> 这一节是整份文档最重要的部分。理解这 5 件事，剩下的都是查 API。

### 3.1 `Operation`：I/O 完成行为

LibXR 里**没有"发起 I/O 然后自己想办法收尾"这回事**。发起时就把完成行为绑进去：

```cpp
using ReadOperation  = Operation<ErrorCode>;
using WriteOperation = Operation<ErrorCode>;

enum class OperationType : uint8_t { CALLBACK, BLOCK, POLLING, NONE };
enum class OperationPollingStatus : uint8_t { READY, RUNNING, DONE, ERROR };

Operation();                                       // NONE     —— 忽略结果
Operation(Semaphore& sem, uint32_t timeout = UINT32_MAX);  // BLOCK    —— 阻塞等
Operation(Callback& cb);                           // CALLBACK —— 回调
Operation(OperationPollingStatus& status);         // POLLING  —— 轮询状态变量
```

四种用法：

```cpp
/* ① 阻塞写（线程上下文专用！） */
LibXR::Semaphore sem;
LibXR::WriteOperation op_block(sem, 100);          // 100ms 超时
uart.Write("hello", op_block);                     // 返回后即写完（或超时）

/* ② 回调读（可在 ISR 安全触发回调） */
auto cb = LibXR::Callback<LibXR::ErrorCode>::Create(
    [](bool in_isr, int, LibXR::ErrorCode ec) { /* 处理 */ }, 0);
LibXR::ReadOperation op_cb(cb);
uart.Read(buffer, op_cb);

/* ③ 轮询 */
auto st = LibXR::ReadOperation::OperationPollingStatus::READY;
LibXR::ReadOperation op_poll(st);
uart.Read(buffer, op_poll);
if (st == LibXR::ReadOperation::OperationPollingStatus::DONE) { /* 成功 */ }

/* ④ 忽略结果 */
uart.Write("fire and forget", LibXR::WriteOperation{});
```

**铁律：`BLOCK` 绝不能进 ISR**（它内部必然走到 `sem->Wait(...)`）。ISR 里只能 `CALLBACK` / `POLLING` / `NONE`。

常用端口语义速记：

| 情况 | 行为 |
|---|---|
| 端口已被占用 | 返回 `ErrorCode::BUSY` |
| `data.size_ == 0` 的 **写** | **直接返回成功**（不等待） |
| `data.size_ == 0` 的 **读** | 语义是"等到有任意数据可读" |
| `BLOCK` 超时 | 返回 `TIMEOUT`，且**超时是"脱钩"不是"取消"**，迟到完成不会算给你 |

### 3.2 `in_isr`：上下文是接口的一部分

凡是可能在中断/回调上下文执行的接口，都会显式带 `bool in_isr`：

```cpp
uart.Read(data, op, /*in_isr=*/true);
can.Register(cb, ...);            // cb 首参就是 bool in_isr
topic.PublishFromCallback(data, /*in_isr=*/true);
server.ParseDataFromCallback(raw, /*in_isr=*/true);
sem.PostFromCallback(/*in_isr=*/true);
event.ActiveFromCallback(list, id, /*in_isr=*/true);
ASSERT_FROM_CALLBACK(ptr != nullptr, in_isr);
```

要点：
- **`FromCallback` ≠ 此刻一定在硬中断里**，它的意思是"需要 callback-safe 语义"，`in_isr` 参数用来区分具体路径。
- `ASync` 的工作线程回调收到的 `in_isr` 恒为 `false`（它在线程里跑）。
- Linux 主机后端会忽略 `in_isr`，所以**别用 Linux 测试去验证 ISR 正确性**。

### 3.3 `Port` 与 `STDIO`

`ReadPort` / `WritePort` 是所有流式 I/O 的软件侧门面（内部是 `SPSCQueue` 组织的无锁队列 + 原子 busy 状态）：

```cpp
LibXR::ReadPort  rp(bufsize);      // 默认 128
LibXR::WritePort wp(queue_size, bufsize);  // 默认 3 元信息槽 + 128 数据缓存
ErrorCode operator()(RawData/ConstRawData, Read/WriteOperation&, bool in_isr = false);

rp.Size(); rp.EmptySize(); rp.Readable();
wp.Size(); wp.EmptySize(); wp.Writable();
rp.ProcessPendingReads(in_isr);    // 数据到达后推进挂起的读请求
```

**注意：没有任何驱动继承 `ReadPort`/`WritePort`** —— 它们是**组合**关系：
- `UART` 公开成员 `read_port_` / `write_port_`，`Read()/Write()` 只是转发；
- `I2C` 直接以引用接收 `ReadOperation&`/`WriteOperation&`；
- `SPI` 用别名 `using OperationRW = WriteOperation;`；
- `CAN` 完全不用端口模型，用回调订阅。

全局标准输出（`printf` 的替代）：

```cpp
LibXR::STDIO::write_ = &usart6.write_port_;        // 或 usb_cdc.write_port_
LibXR::STDIO::Printf<"cnt=%d, yaw=%.2f\r\n">(cnt, yaw);
LibXR::STDIO::Print<"hello\r\n">();
```

**编译期格式化**（不是运行期动态格式串！）：

```cpp
constexpr LibXR::Format<"x={:+05d} {:#x} {}"> fmt{};
LibXR::Print::FormatTo(sink, fmt, 7, 42U, "ok");
LibXR::Print::PrintfTo<"%+05d %#x %s">(sink, 7, 42U, "ok");
char buf[16];
int n = LibXR::Print::PrintfIntoBuffer<"%d %s">(buf, sizeof(buf), 123, "xy");  // snprintf 语义
```

批量写（一次锁端口、链式追加、析构自动提交）：

```cpp
LibXR::WriteOperation op;
{
  LibXR::WritePort::Stream s(&uart.write_port_, op);
  s << header << payload << tail;
}   // 析构时自动 Commit()
```

### 3.4 数据流分层：ISR 交接 / 线程展开

这是 LibXR 最想让你养成的习惯，也是它性能数据的来源：

```
硬件中断 / DMA 完成
      │  只做：缓冲切换、数据搬运、端点 rearm、状态推进
      ▼
  [ 无锁交接 ]  SPSCQueue / DoubleBuffer / Flag::Atomic / Topic::PublishFromCallback
      │
      ▼
  线程 / 任务       ← 解析协议、算控制、发日志、跑业务
```

反面模式（旧工程里到处都是）：在 ISR 里直接解析协议帧、直接调用应用层对象方法、直接改全局状态。

### 3.5 内存纪律

- **所有堆分配只发生在初始化期**，构造后永不析构。
- `Callback::Create()` / `Timer::CreateTask()` / `Thread::Create()` / `Topic::CreateTopic()` / `HardwareContainer::Register()` **内部都有 `new`** → 只应在 `app_main()` 或模块构造函数里调用一次。
- **不要**在回调/ISR/控制环里创建 `Callback`、`Timer`、`Topic`。
- `Kinematic::Joint` 构造、`EndPoint::CalcBackward()` 首次调用也会分配 —— 机器人运动学要在初始化期把对象建好。

---

## 4. API 速查

> 全部来自本工程 submodule 源码核对。头文件统一 `#include <libxr.hpp>`，命名空间 `LibXR`。

### 4.1 系统层（`system/<os>/`）

**Thread**（`thread.hpp`）
```cpp
enum class Priority : uint8_t { IDLE, LOW, MEDIUM, HIGH, REALTIME, NUMBER };
void Create(ArgType arg, void (*fn)(ArgType), const char* name, size_t stack_depth, Priority);
static Thread Current();
static uint32_t GetTime();                          // 毫秒
static void Sleep(uint32_t ms);
static void SleepUntil(MillisecondTimestamp& last, uint32_t period);  // 周期循环，自动更新 last
static void Yield();
```
FreeRTOS 下优先级映射：`IDLE=0, LOW=STEP, MEDIUM=2*STEP, HIGH=3*STEP, REALTIME=4*STEP`，其中 `STEP=(configMAX_PRIORITIES-1)/5`，并有 `static_assert(configMAX_PRIORITIES >= 6)`。
**没有 `SleepMs`/`SleepUs`**；微秒延时用 `Timebase::DelayMicroseconds(us)`（忙等待）。

**Semaphore**（`semaphore.hpp`）
```cpp
Semaphore(uint32_t init_count = 0);
void Post();                                   // 线程上下文
void PostFromCallback(bool in_isr);            // 中断/回调
ErrorCode Wait(uint32_t timeout = UINT32_MAX); // 毫秒相对超时 → OK / TIMEOUT
size_t Value();
```

**Mutex**（`mutex.hpp`）
```cpp
ErrorCode Lock();  ErrorCode TryLock();  void Unlock();   // TryLock 失败返回 BUSY
class LockGuard { LockGuard(Mutex&); ~LockGuard(); };      // 唯一的 RAII 类
```
**只能在任务上下文使用，ISR 里禁止。**

**Timer**（`timer.hpp`，纯静态毫秒调度器）
```cpp
static TimerHandle CreateTask(void (*fn)(ArgType), ArgType arg, uint32_t cycle_ms);  // cycle>0
static void Add(TimerHandle);      // 加入调度；首次 Add 会创建管理线程
static void Start(TimerHandle);  static void Stop(TimerHandle);
static void SetCycle(TimerHandle, uint32_t cycle_ms);
static void Refresh();  static void RefreshTimerInIdle();   // 裸机下自动调用，无需手动
```
回调末尾**没有 `in_isr` 参数**（它跑在线程上下文）。默认 1ms 精度。

**ASync**（`async.hpp`）
```cpp
ASync(size_t stack_depth, Thread::Priority);
using Job = Callback<ASync*>;
ErrorCode AssignJob(Job);                    // 线程提交
ErrorCode AssignJobFromCallback(Job, bool in_isr);
Status GetStatus();                          // READY/BUSY/DONE，取走 DONE 后自动复位
```
一个 `ASync` = 一个工作线程 + 一个信号量。裸机（`none` 后端）退化为同步直调。

**Timebase**（全静态）
```cpp
static MicrosecondTimestamp GetMicroseconds();
static MillisecondTimestamp GetMilliseconds();
static bool IsReady();
static void DelayMicroseconds(uint32_t us);   // 忙等待，不挂起任务
```
**没有 `Time::Now()`，没有 `MicrosecondTimer`。**

### 4.2 数据结构（`structure/`）

| 类 | 语义 | 关键接口 |
|---|---|---|
| `Queue<T>` | **无并发保证**，需外部同步 | `Push/Pop/Peek`、`PushBatch/PopBatch`、`Overwrite`、`operator[]`（支持负索引）、`Size/MaxSize/EmptySize/Reset` |
| `SPSCQueue<T>` | 单生产单消费 **lock-free** | 同上 + `PushWithWriter(...)`、`PopWithReader(...)`（在队列内视图上直接读写，省一次拷贝） |
| `MPMCQueue<T>` | 多生产多消费有界队列 | 要求 `T` **trivially copyable + trivially destructible** |
| `Stack<T>` | 线程安全定容栈（内部 `Mutex`） | `Push/Pop/Peek/Insert/Delete/Reset`、`operator[]`。**不适用中断上下文** |
| `List` / `LockFreeList` | 线程安全链表 / 无锁只增链表 | `Add`、`Foreach<Data>(func)`。节点由用户持有；`BaseNode` 析构会断言已脱离链表 |
| `RBTree<Key>` | 有序树（`Mutex` 保护） | `Insert/Delete/Search/Foreach/ForeachDisc` |
| `DoubleBuffer` | 双缓冲（SPI 驱动即基于它） | `Init/Reset`、`ActiveBuffer/PendingBuffer`、`FillPending/EnablePending/Switch`、`Get/SetActiveLength` |
| `ObjectPool<Data>` | RAII 对象池，句柄自动归还 | `Acquire(handle)`；句柄 `Get/operator->/*/Index/Reset`，move-only |
| `LockFreePool<Data>` | 无锁**无序**槽池 | `Put/Get/PutToSlot/GetFromSlot/RecycleSlot`；**不是 FIFO** |
| `Pipe` | 单向管道（一条无锁字节队列连读写端） | `GetReadPort()/GetWritePort()` |

三种队列怎么选：
> **只在 ISR/线程之间传数据 → `SPSCQueue`；多个上下文共享发送队列 → `MPMCQueue`；单线程内部 FIFO → `Queue`。**

### 4.3 中间件（`middleware/`）

**Topic（发布订阅，最核心）**
```cpp
template <typename Data> static Topic CreateTopic(const char* name,
                                                 Domain* domain = nullptr,
                                                 bool multi_publisher = false);
void Publish(Data&, MicrosecondTimestamp ts = NowTimestamp());
void PublishFromCallback(Data&, bool in_isr);
void PublishFromCallback(Data&, MicrosecondTimestamp, bool in_isr);
void RegisterCallback(Callback&);
```

四种订阅者：

| 订阅者 | 写法 | 语义 |
|---|---|---|
| `SyncSubscriber<T>` | `Topic::SyncSubscriber<T> sub(topic, received); sub.Wait(1000);` | 写进你提供的对象；同一时刻只允许一个挂起等待 |
| `ASyncSubscriber<T>` | `sub.StartWaiting(); ... if (sub.Available()) v = sub.GetData();` | **必须先 `StartWaiting()`**；`GetData()` 后回到 IDLE，不重新 Start 就收不到下一条 |
| `QueuedSubscriber` | `Topic::QueuedSubscriber(topic, spsc_queue);` | 积压到 `SPSCQueue`；**队满直接丢本次发布，不阻塞发布者** |
| `Callback` | `Topic::Callback::Create(lambda, arg); topic.RegisterCallback(cb);` | 发布即执行。回调可收 `T`/`T&`/`const T&`、`MessageView<T>`、`RawMessageView` |

**Topic 的当前语义（重要，别按旧资料写）**：
- 精确类型匹配（`payload_type_id + payload_size + payload_alignment`）；
- **不保存"最近一次消息"**，没有 `DumpData()`；
- `multi_publisher=false` 走轻量原子快路径，`true` 改走 `Mutex`；
- 队列后端是 `SPSCQueue`（不再是旧的 `LockFreeQueue`）。

**Packet / Server（把 Topic 打包成字节流，用于板间/上位机）**
```cpp
LibXR::Topic::PackedData<T> packet;
topic.PackData(value, packet, LibXR::MicrosecondTimestamp(123456));
topic.PackData(value, packet);                     // 自动打时间戳

LibXR::Topic::Server server(512);                  // 暂存缓冲必须 ≥ PACK_BASE_SIZE + payload
server.Register(topic);
size_t n = server.ParseData(LibXR::ConstRawData(packet));
server.ParseDataFromCallback(raw, /*in_isr=*/true);
```
固定包头 **17 字节**（`PACK_BASE_SIZE`）：`prefix 0x5A` + 24bit 长度 + topic 名 CRC32 + 48bit 微秒时间戳 + `version 0x01` + 头部 CRC8，包尾再一个 CRC8。

**Event**（事件号分发，可跨 Event 桥接）
```cpp
evt.Register(0x10, cb);
evt.Active(0x10);                                  // 线程
auto list = evt.GetList(0x1234);
evt.ActiveFromCallback(list, 0x1234, true);        // ISR
dst.Bind(src, 0xA, 0xB);                           // src 的 0xA → dst 的 0xB
```

**Logger**
```cpp
XR_LOG_DEBUG("v=%d", v);   XR_LOG_INFO("start");
XR_LOG_PASS("ok");          XR_LOG_WARN("low");   XR_LOG_ERROR("fail");
```
等级值 `ERROR 0 / WARN 1 / PASS 2 / INFO 3 / DEBUG 4`，由 `LIBXR_LOG_LEVEL` 控制，**未达等级的宏在编译期被移除**。默认发布到 `/xr/log` 主题。**官方明确提醒：ISR 热路径要评估格式化开销，别在 1kHz 中断里打日志。**

**Database（掉电保存，就是你要的参数持久化）**
```cpp
LibXR::STM32Flash flash(FLASH_SECTORS, FLASH_SECTOR_NUMBER, /*start_sector=*/11);
LibXR::DatabaseRawSequential db(flash);        // 或 DatabaseRaw<4> db(flash, 128);
LibXR::Database::Key<float>  kp(db, "yaw_kp", 1.6f);
kp = 2.5f;                                     // 赋值即写库
kp.Load();                                     // 显式回读
float v = static_cast<float>(kp);              // 取值（不会自动 Load）
```
主备块交替写 + 校验位，可断电恢复。支持所有 POD 类型。**写入发生在赋值那一刻，所以别在高频路径赋值。**

**RamFS + Terminal（在线调试 / 调参）**
```cpp
LibXR::RamFS ramfs("XRobot");

/* 命令 = RamFS 里的可执行文件 */
auto cmd = LibXR::RamFS::CreateFile<int*>("echo", [](int* arg, int argc, char** argv) {
    LibXR::STDIO::Printf<"arg=%d\r\n">(*arg);
    return 0;
  }, &my_arg);
ramfs.Add(cmd);

/* 终端：串口或 USB CDC */
LibXR::Terminal<32, 32, 5, 5> terminal(ramfs);   // 模板参：读缓冲/行/参数数/历史数
// 方式 A：独立线程
LibXR::Thread t; t.Create(&terminal, terminal.ThreadFun, "term", 1024, LibXR::Thread::Priority::MEDIUM);
// 方式 B：塞进软定时器（必须加 static，生命周期要长于定时器）
static LibXR::Terminal<32,32,5,5> term2(ramfs);
auto h = LibXR::Timer::CreateTask(term2.TaskFun, &term2, 10);
LibXR::Timer::Add(h); LibXR::Timer::Start(h);
```
内建 `ls`/`cd`，支持 ANSI 光标、Tab 路径补全、上下键历史。
**注意：没有 `Terminal::Register()`，命令就是 RamFS 里的 `FileType::EXEC` 文件。**

**app_framework（模块化）**
```cpp
class MyApp : public LibXR::Application { public: void OnMonitor() override; };

LibXR::HardwareContainer hw(
    LibXR::Entry<LibXR::UART>{usart6, {"usart6", "console"}},
    LibXR::Entry<LibXR::CAN>{can1,  {"can1"}});
auto* u = hw.Find<LibXR::UART>("console");
auto* c = hw.FindOrExit<LibXR::CAN>({"can1", "chassis"});

LibXR::ApplicationManager appmgr;
appmgr.Register(my_app);
while (true) { appmgr.MonitorAll(); LibXR::Thread::Sleep(10); }
```

### 4.4 驱动（`driver/`）

| 驱动 | 构造/关键接口 | 说明 |
|---|---|---|
| `STM32TimerTimebase` | `timebase(&htim10)` | 用 TIM 做基准；裸机可用 Systick 版 `STM32Timebase` |
| `STM32PowerManager` | 默认构造 | `Reset()/Shutdown()/JumpToBootloader()`，返回 `void` |
| `STM32UART` | `(&huart6, dma_buff_rx, dma_buff_tx, tx_queue_size)` | **构造即自动 `SetRxDMA()` → `HAL_UARTEx_ReceiveToIdle_DMA` + DMA 循环模式** |
| `STM32CAN` | `(&hcan1, queue_size)` | **构造即自动 `Init()`**（配过滤器、启 CAN、开 RX FIFO0 中断） |
| `STM32CANFD` | `(&hfdcan1, queue_size)` | F407 无此硬件 |
| `STM32Flash` | `(FLASH_SECTORS, FLASH_SECTOR_NUMBER, start_sector)` | 传扇区表；`start_sector` 决定数据区起点 |
| `STM32Watchdog` | `(&hiwdg, timeout_ms, feed_ms)` | 见 6.10 |
| `STM32ADC` | `(&hadc1, buf, {CH1, CH2}, vref)` | `GetChannel(i)`；**强烈建议开 DMA** |
| `STM32SPI` | `(&hspi1, rx_buf, tx_buf, dma_min_size)` | 需在 CubeMX 开 DMA + SPI 中断 |
| `STM32I2C` | `(&hi2c1, buf, dma_min_size)` | 需开 DMA + 中断 |

**CAN 基类接口（重点）**
```cpp
enum class Type : uint8_t { STANDARD, EXTENDED, REMOTE_STANDARD, REMOTE_EXTENDED, ERROR, TYPE_NUM };
#pragma pack(push,1)
struct ClassicPack { uint32_t id; Type type; uint8_t dlc; uint8_t data[8]; };
#pragma pack(pop)

enum class FilterMode : uint8_t { ID_MASK, ID_RANGE };   // MASK: (id&start)==end  RANGE: start<=id<=end
void Register(Callback cb, Type type, FilterMode mode = FilterMode::ID_RANGE,
              uint32_t start_id_mask = 0, uint32_t end_id_mask = UINT32_MAX);
virtual ErrorCode AddMessage(const ClassicPack& pack) = 0;      // 发送（不是 Send）

struct ErrorState { uint8_t tx_error_counter, rx_error_counter;
                    bool bus_off, error_passive, error_warning; };
virtual ErrorCode GetErrorState(ErrorState&) const;             // 默认 NOT_SUPPORT
```
错误上报用虚拟 ID 空间（`0xFFFF0000` 起）与真实 ID 不冲突，由 `ErrorID` 枚举给出具体类别（BUS_OFF / ACK / STUFF / CRC ...）。

**UART 基类**：`Read()/Write()` 转发到 `read_port_`/`write_port_`；`SetConfig(Configuration{baudrate, parity, data_bits, stop_bits})`。

### 4.5 数学与工具（`utils/`）

| 模块 | 内容 |
|---|---|
| `PID<Scalar>` | `Param{k, p, i, d, i_limit, out_limit, cycle}`；`Calculate(sp, fb, dt)` 或 `Calculate(sp, fb, fb_dot, dt)`。**微分作用于反馈**（`-d·dfb/dt`，避免设定值突跳冲击）；带抗积分饱和；`i_limit`/`out_limit` 为 0 时退化为纯 PD/P。`cycle=true` 时按周期量（角度 360°/yaw）算误差 |
| `CycleValue<Scalar>` | 周期量归一化（`static Calculate(v)`） |
| `Transform` | `Position` / `Axis::X()::Y()::Z()` / `EulerAngle`（`ToQuaternion()` 默认 ZYX）/ `RotationMatrix`（**默认单位阵**）/ `Quaternion`（**默认单位四元数**）/ `Transform{rotation, translation}`。**`operator-()` 是"逆"不是"取负"** |
| `Inertia` / `CenterOfMass` | `Translate(p)`（平行轴定理）、`Rotate(R/q)`；`CenterOfMass` 可 `+=` 合成 |
| `Kinematic` | `namespace Kinematic`：`Joint` / `Object` / `StartPoint` / `EndPoint`；`CalcForward()` / `CalcBackward(dt,max_step,max_err,step)`（雅可比伪逆迭代） / `CalcTargetForward()` / `CalcInertia()` / `CalcCenterOfMass()`。**云台二连杆/三连杆解算可直接用** |
| `Flag::Atomic` / `Flag::Plain` | `Set/Clear/IsSet/TestAndSet/TestAndClear/Exchange`；`ScopedRestore<FlagT>` 作用域自动还原。**不是锁** |
| `Memory::FastCopy/FastMove/FastSet/FastCmp` | 手写优化的内存操作（比 libc 快） |
| `String<N>` / `RuntimeStringView<"...">` | 定长字符串 / 运行期格式化的长寿命字符串视图 |
| `crc.hpp` | CRC 计算 |
| `float_encoder.hpp` | float ↔ 字节编码 |

---

## 5. 开发流程

### 5.1 加一个外设（CubeMX → 生成代码）

```
① CubeMX 里配置引脚 / 时钟 / DMA / 中断 / Rank   （ioc 文件保存）
② 命令行：xr_cubemx_cfg -d .
   └─ 内部依次：更新 LibXR submodule → xr_parse_ioc 生成 .config.yaml
                → xr_gen_code_stm32 生成 User/app_main.cpp
                → xr_stm32_cmake 更新 CMake 集成
③ 改 User/libxr_config.yaml 里的 buffer/queue 大小等参数
④ 再跑一次：xr_gen_code_stm32 -i ./.config.yaml -o ./User/app_main.cpp
⑤ cmake --build build/Debug
```

**加外设的硬性要求（官方逐条）**：
- ADC：强烈建议开 DMA。DMA 模式要求"每通道唯一 Rank + 连续转换 + DMA 连续请求 + DMA 循环"；轮询模式只能有 1 个 Rank。
- SPI / I2C：必须在 CubeMX 开 DMA **和**对应中断，否则生成的 buffer 会退化成 `{nullptr, 0}`。
- UART：开中断 + DMA。
- CAN：生成器**不管过滤器/FIFO**（`STM32CAN` 自己配了 FIFO0 全通滤波器）。
- IWDG：**`MX_IWDG_Init()` 会直接把看门狗打开且无法关闭**，官方建议在 `Project Manager → Advanced Settings` 里关掉该函数的生成与调用，改用 `STM32Watchdog`。
- USB CDC：如果要用 XRUSB，**必须关掉其他 USB 协议栈**（STM32 USB Device 库、USBX），否则冲突。

### 5.2 写一个模块（可选，用 XRobot 时）

```bash
# 创建模块骨架（生成带 MANIFEST 的头文件 + CMakeLists + README）
xrobot_create_mod GimbalCtrl --desc "云台控制" --hw can1 can2 --constructor kp=1.0

# 解析校验（依赖树基于头文件里的 MODULE MANIFEST V2）
xrobot_mod_parser --path ./Modules/GimbalCtrl/

# 加实例到 User/xrobot.yaml 并生成主函数
xrobot_add_mod GimbalCtrl --instance-id gimbal
xrobot_gen_main --config User/xrobot.yaml --output User/xrobot_main.hpp
```

模块头文件里的 MANIFEST 是唯一真相源：

```cpp
/* === MODULE MANIFEST V2
module_description: 云台控制
constructor_args: []
template_args: []
required_hardware:
  - can1
  - can2
depends: []
=== END MANIFEST === */
```

`User/xrobot.yaml`：
```yaml
global_settings:
  monitor_sleep_ms: 1
modules:
  - id: gimbal
    name: GimbalCtrl
    constructor_args:
      kp: 1.6
```

生成的入口会长这样：
```cpp
static void XRobotMain(LibXR::HardwareContainer& hw) {
  LibXR::ApplicationManager appmgr;
  static GimbalCtrl gimbal(hw, appmgr, 1.6);
  while (true) { appmgr.MonitorAll(); LibXR::Thread::Sleep(1); }
}
```
然后你在 `app_main()` 的 User Code 区里调 `XRobotMain(peripherals);`。

> **本工程当前还没建 `Modules/` 目录**，`XROBOT_MODULES_DIR` 已指向它。要不要上 XRobot 由你决定——不上也完全能用 LibXR（手写模块类即可）。

### 5.3 把调试链路先搭起来（建议第一步就做）

```cpp
/* app_main.cpp 的 User Code 区里 */
LibXR::STDIO::write_ = &usart6.write_port_;     // 或 USB CDC 的 write_port_

/* 终端 */
static LibXR::RamFS ramfs("Robot");
static LibXR::Terminal<64, 64, 8, 8> term(ramfs);
auto term_task = LibXR::Timer::CreateTask(term.TaskFun, &term, 10);
LibXR::Timer::Add(term_task);
LibXR::Timer::Start(term_task);

/* 之后就能在串口里打 ls / cd，并执行你注册的命令 */
```
有了终端和日志，后面调试 CAN 才有抓手。

---

## 6. 步兵 Cookbook

> 下面代码按已验证的 API 写，可直接作为起点。`hw` 指 `HardwareContainer`。

### 6.1 CAN 收电机反馈（回调只做搬运）

```cpp
#include <libxr.hpp>
using namespace LibXR;

/* 电机反馈的中间表示 —— 由线程消费，所以必须 trivially copyable */
struct MotorFb { uint16_t id; uint16_t angle; int16_t rpm; int16_t cur; uint8_t temp; };

/* 全局（初始化期构造一次） */
static SPSCQueue<MotorFb> g_motor_queue(64);       // 中断 → 线程
static Flag::Atomic g_motor_dirty;

static void OnCanRx(bool in_isr, const CAN::ClassicPack& p)
{
  /* ⚠️ 只做搬运：不解析协议、不打印、不加锁、不分配 */
  MotorFb fb{};
  uint32_t std_id = p.id & 0x7FFu;
  fb.id    = static_cast<uint16_t>(std_id);
  fb.angle = static_cast<uint16_t>((p.data[0] << 8) | p.data[1]);
  fb.rpm   = static_cast<int16_t>((p.data[2] << 8) | p.data[3]);
  fb.cur   = static_cast<int16_t>((p.data[4] << 8) | p.data[5]);
  fb.temp  = p.data[6];
  g_motor_queue.Push(fb);          // 队满丢弃（无阻塞）
  g_motor_dirty.Set();
}

/* 初始化期注册：把 0x201~0x204 的帧交给回调 */
static CAN::Callback g_can_cb = CAN::Callback::Create(OnCanRx, 0);
can1.Register(g_can_cb, CAN::Type::STANDARD, CAN::FilterMode::ID_RANGE, 0x201, 0x204);

/* 线程侧消费 */
void MotorUpdate()
{
  if (!g_motor_dirty.TestAndClear()) { return; }
  MotorFb fb{};
  while (g_motor_queue.Pop(fb) == ErrorCode::OK) {
    /* 解析 + 更新电机对象（这里可以慢） */
  }
}
```

**要点**：
- 回调签名是 `void(bool in_isr, const ClassicPack&)`，`pack` 是**只读引用**，不能存起来异步访问；
- 一条 ID 区间只注册一次，靠 `FilterMode::ID_RANGE` 做硬过滤，**不要学旧工程"广播给所有对象各自比 ID"**；
- 队满策略是**丢弃**。1kHz 控制环下队列长度要按最坏延迟评估（64 条 ≈ 64ms 余量）。

**总线诊断（旧工程完全没有的能力）**：

```cpp
static void OnCanError(bool in_isr, const CAN::ClassicPack& p)
{
  if (!CAN::IsErrorId(p.id)) { return; }
  switch (CAN::ToErrorID(p.id)) {
    case CAN::ErrorID::CAN_ERROR_ID_BUS_OFF:         /* 进保护 */ break;
    case CAN::ErrorID::CAN_ERROR_ID_ERROR_PASSIVE:   /* 告警 */   break;
    default: break;
  }
}
can1.Register(err_cb, CAN::Type::ERROR, CAN::FilterMode::ID_RANGE,
              CAN::FromErrorID(CAN::ErrorID::CAN_ERROR_ID_GENERIC),
              CAN::FromErrorID(CAN::ErrorID::CAN_ERROR_ID_OTHER));

/* 也可以主动查 */
CAN::ErrorState es{};
if (can1.GetErrorState(es) == ErrorCode::OK && es.bus_off) { /* ... */ }
```

### 6.2 CAN 发电流

```cpp
/* 每条控制帧一个 ClassicPack，字节语义集中在一个打包函数里 —— 一个写者 */
static ErrorCode SendChassisCurrent(CAN& can, int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
  CAN::ClassicPack p{};
  p.id = 0x200;  p.type = CAN::Type::STANDARD;  p.dlc = 8;
  p.data[0] = static_cast<uint8_t>(m1 >> 8);  p.data[1] = static_cast<uint8_t>(m1);
  p.data[2] = static_cast<uint8_t>(m2 >> 8);  p.data[3] = static_cast<uint8_t>(m2);
  p.data[4] = static_cast<uint8_t>(m3 >> 8);  p.data[5] = static_cast<uint8_t>(m3);
  p.data[6] = static_cast<uint8_t>(m4 >> 8);  p.data[7] = static_cast<uint8_t>(m4);
  return can.AddMessage(p);          // 非阻塞，进内部发送队列
}
```

对比旧工程的病：**旧代码里 0x401 一帧的 8 个字节由 5 个函数分别写**（`portSetMove` 写 0-3、`setSpin` 写 4-5、`Can_Calc` 写 6、`portSetChassicStop` 全写、`RC_Key` 又写）。LibXR 的 `ClassicPack` 就是一个结构体 —— **一帧一个写者**，天然消除这类问题。

### 6.3 电机抽象层怎么搭（结合旧工程教训）

旧工程的问题：`cMotor` 是上帝对象（通信 + 换算 + 控制算法 + 滤波器 + 视觉标志 + 错误处理全在一个类里），而且 CAN 驱动反过来 `#include` 应用头。

LibXR 下的正确切法：

```cpp
namespace motor {

/* ① 型号参数：一张表说清，不做 if-else 链 */
enum class Model : uint8_t { GM6020_CUR, GM6020_VOLT, M3508, M2006_P36, MF9025 };

struct ModelSpec {
  Model    model;
  uint8_t  rx_id;         // 反馈帧 ID
  uint8_t  tx_id;         // 控制帧 ID（0x1FF/0x200/0x2FF/0x1FE...）
  uint8_t  tx_offset;     // 在 8 字节帧内的字节偏移
  float    ratio;         // 减速比
  float    encoder_max;   // 编码器量程（8192 / 65535）
  bool     byte_swapped;  // LK 系列字节序相反
};

/* ② 反馈解析：纯函数，与 CAN 驱动无关 */
struct State { float angle_deg; float speed_dps; float cur; float temp; int32_t rounds; };

inline State Parse(const ModelSpec& s, const uint8_t* d, int32_t& rounds, uint16_t& last_angle);

/* ③ 电机对象：只管"状态 + 换算"，不含控制算法 */
class Motor {
 public:
  Motor(CAN& can, const ModelSpec& spec);
  ErrorCode SendCurrent(int16_t cur);      // 内部调 can.AddMessage
  const State& GetState() const;
  bool  IsOnline() const;                  // 由超时逻辑维护
 private:
  CAN& can_; const ModelSpec& spec_; State st_{}; int32_t rounds_ = 0; uint16_t last_ = 0;
};

}  // namespace motor
```

**控制算法独立出来**（LibXR 已提供 `PID`，滑模/其他自己写）：

```cpp
struct Axis {
  motor::Motor motor;
  LibXR::PID<float> pid;
  float target = 0.0f;
  void Update(float dt) {
    float out = pid.Calculate(target, motor.GetState().speed_dps, dt);
    motor.SendCurrent(static_cast<int16_t>(out));
  }
};
```

**在线检测**（旧工程有 4 套 `online/times`，云台一套都没有）：

```cpp
struct Health { uint32_t last_tick_ms; uint32_t timeout_ms; bool online; };
/* CAN 回调里更新 last_tick_ms；线程里用 Timer 或每帧检查：
   online = (Thread::GetTime() - last_tick_ms) < timeout_ms;            */
```

### 6.4 串口 IMU（如 WT901C）

```cpp
static uint8_t imu_rx[128];
static uint8_t imu_tx[64];
STM32UART imu_uart(&huart1, {imu_rx, sizeof(imu_rx)}, {imu_tx, sizeof(imu_tx)}, 5);
/* 注意：构造函数里已经自动开了 HAL_UARTEx_ReceiveToIdle_DMA + 循环 DMA，
   不需要你自己 __HAL_UART_ENABLE_IT(IDLE)，也不需要手工复位 DMA 计数器 */

/* 线程里按"处理一波"的节奏读 */
static LibXR::Semaphore imu_sem;
void ImuTask(void*)
{
  for (;;) {
    uint8_t buf[64];
    LibXR::Semaphore s;
    LibXR::ReadOperation op(s, 20);                  // 最多等 20ms
    if (imu_uart.Read({buf, sizeof(buf)}, op) == LibXR::ErrorCode::OK) {
      /* 解析这一批字节（校验、解算） */
    }
  }
}
```
> **这正是旧工程手搓的一大堆活**：云台原来自己 `__HAL_UART_ENABLE_IT(UART_IT_IDLE)` + 在 `it.c` 里插函数 + 手查 `UART_FLAG_IDLE` + `HAL_UART_DMAStop` + `__HAL_DMA_SET_COUNTER` + 重新 `Receive_DMA`，还搞出了缓冲区越界 1 字节。LibXR 的 `STM32UART` 内部就是用 `HAL_UARTEx_ReceiveToIdle_DMA` + `dma_size - __HAL_DMA_GET_COUNTER` 的位置差做环形缓冲，**这些手工活全部消失**。

### 6.5 USB CDC 接视觉上位机

用 XRUSB 的 `CDCUart`，它**直接继承 `LibXR::UART`** —— 也就是说上位机原有协议不用改，你还能顺手挂上 `Terminal` 和 `Logger`。

```cpp
/* 由 CodeGenerator 生成（.ioc 里启用 USB_OTG_FS + CDC，并在 libxr_config.yaml 里配 vid/pid） */
STM32USBDeviceOtgFS usb_dev(...);
LibXR::USB::CDCUart cdc(...);

/* 用起来和串口完全一样 */
cdc.Write(data, op);
cdc.Read(buf, op);
LibXR::STDIO::write_ = &cdc.write_port_;      // 调试输出走 USB
```

**注意事项**：
- 用 XRUSB 就必须**关掉 STM32 USB Device 库 / USBX**，否则抢硬件；
- F407 走 `OtgFS`；
- 官方对 STM32 `USB_DEVICE_FS` 的明确建议：**不推荐硬件双缓冲**（不支持 DMA、占用 PMA、加速作用不高于 LibXR 的软件双缓冲）；
- VID:PID 复用官方 `0x1D50:0x6199` 时，Serial 必须遵守 `<厂商前缀>-<产品前缀>-<UID>` 规则，厂商前缀需申请登记（官方已分配列表里有青大 RM 未来战队 `QDU-Future`）。序列号可用芯片 UID。

### 6.6 板间通信协议（云台 ↔ 底盘）

旧工程是手写字节 + 两块板各实现一份协议。LibXR 用 `Topic` + `Packet`：

```cpp
/* 双板共用同一份头文件（放在 Modules/ 或一个公共 include 目录里） */
namespace proto {
  struct ChassisCmd { int16_t vx, vy, spin; uint8_t mode; };   // 云台 → 底盘
  struct GimbalFb   { int16_t yaw_angle, pitch_angle; uint8_t aim_state; };  // 底盘 → 云台
  enum class Mode : uint8_t { RC = 1, SPIN = 2, FOLLOW = 3, PROTECT = 5 };
}

/* 发送侧 */
LibXR::Topic::Domain domain("link");
auto tx = LibXR::Topic::CreateTopic<proto::ChassisCmd>("chassis_cmd", &domain);
/* 打包成字节 → can.AddMessage(...) 或 uart.Write(...) */

/* 接收侧 */
LibXR::Topic::Server server(256);
server.Register(rx_topic);
/* CAN 回调里只做 server.ParseDataFromCallback({d, len}, in_isr); 或丢进队列后线程解析 */
```
好处：**包头自带 topic 名 CRC32 + 长度 + 时间戳 + 双 CRC**，一块板发、另一块板按名字订阅，**不需要再手写"一个 ID 里 4 个函数写字节"的协议表**。

### 6.7 参数掉电保存（你最需要的那件事）

```cpp
#include "flash_map.hpp"          // 生成物：FLASH_SECTORS[] + FLASH_SECTOR_NUMBER

/* 用最后 1 个扇区（0x080E0000，128KB）做参数区 */
static LibXR::STM32Flash g_flash(FLASH_SECTORS, FLASH_SECTOR_NUMBER, FLASH_SECTOR_NUMBER - 1);
static LibXR::DatabaseRawSequential g_db(g_flash);     // F4 也支持 DatabaseRaw<4>

struct YawParam { float kp, ki, kd, out_max; };
struct PitchParam { float kp, ki, kd, out_max; };

static LibXR::Database::Key<YawParam>   g_yaw_p   (g_db, "yaw_pid",   {200.0f, 0.0f, 0.0f, 16384.0f});
static LibXR::Database::Key<PitchParam> g_pitch_p (g_db, "pitch_pid", {270.0f, 1.0f, 0.0f, 16384.0f});
static LibXR::Database::Key<float>      g_pitch_centre(g_db, "pitch_centre", 0.0f);

/* 初始化期读回来 */
void Params_Load() {
  g_yaw_p.Load();  g_pitch_p.Load();  g_pitch_centre.Load();
  ApplyToControllers(g_yaw_p, g_pitch_p);
}

/* 调参命令里保存（低频，只在用户按键时） */
void Params_Save() { g_yaw_p.Set(current_yaw_param); }   // 赋值即写库
```

⚠️ **三条铁律**（来自前面讨论过的 Flash 特性）：
1. **只在初始化期和"用户按保存"时写**，绝不在控制环里写（一次写可能停顿数百 ms）；
2. 写入前确认参数区**没有和程序区重叠**（`flash_map.hpp` 的扇区表 + linker script 的 `LENGTH` 要一起看）；
3. 烧录新固件时如果烧录器勾了"全片擦除"，参数会一起没了 —— 要么别勾，要么接受重标定。

### 6.8 在线调参与终端

把 6.7 和 `Terminal` 接起来，就得到"上位机调参 → 存 Flash → 上电生效"的闭环：

```cpp
static LibXR::RamFS g_ramfs("Robot");

/* 命令必须是长生命周期对象，所以用 static + 取地址 */
static float g_kp_draft = 0.0f;

static int CmdSetKp(int* /*arg*/, int argc, char** argv)
{
  /* 简化示例：从参数串解析浮点（实际用 strtof 或你自己的解析） */
  g_kp_draft = atof(argv[0]);
  LibXR::STDIO::Printf<"[ok] kp=%f\r\n">(g_kp_draft);
  return 0;
}
static int CmdSave(int*, int, char**)
{
  g_yaw_p.Set({g_kp_draft, 0.0f, 0.0f, 16384.0f});
  LibXR::STDIO::Printf<"[ok] saved\r\n">();
  return 0;
}
static int CmdDump(int*, int, char**)
{
  LibXR::STDIO::Printf<"kp=%f ki=%f\r\n">(g_kp_draft, 0.0f);
  return 0;
}

void Terminal_Init()
{
  g_ramfs.Add(LibXR::RamFS::CreateFile<int*>("setkp", CmdSetKp, nullptr));
  g_ramfs.Add(LibXR::RamFS::CreateFile<int*>("save",  CmdSave,  nullptr));
  g_ramfs.Add(LibXR::RamFS::CreateFile<int*>("dump",  CmdDump,  nullptr));
  static LibXR::Terminal<64, 64, 8, 8> term(g_ramfs);
  auto h = LibXR::Timer::CreateTask(term.TaskFun, &term, 10);
  LibXR::Timer::Add(h);  LibXR::Timer::Start(h);
}
```
串口里就能敲：`setkp 250` → `dump` → `save`。

> 旧工程里对应的东西是 `DebugC.cpp` 那套单字节命令协议（`debugParam` 结构 + 一堆 `#define` 常量），而且**读取端 `Debug_Param()` 的 7 处调用全被注释掉了**——功能写了一半。换到 `Terminal` + `Database` 之后，"能调、能存、能读回"是一次做完的。

### 6.9 控制环与周期任务

```cpp
void GimbalLoop(void*)
{
  auto last = LibXR::Timebase::GetMilliseconds();
  const float dt = 0.001f;                 // 1kHz
  for (;;) {
    LibXR::Thread::SleepUntil(last, 1);    // 1ms 周期，防累计漂移
    /* ① 取输入（主题/队列，都是非阻塞的） */
    /* ② 算控制 */
    /* ③ 发 CAN */
  }
}

/* 初始化期（app_main 的 User Code 区） */
static LibXR::Thread gimbal_thread;
gimbal_thread.Create(nullptr, GimbalLoop, "gimbal", 2048, LibXR::Thread::Priority::HIGH);
```

**优先级建议（旧工程最大的坑就在这）**：
旧云台把控制环设成 `osPriorityIdle`（**和空闲任务同级**），被 INS 任务和高频中断随便抢占。LibXR 的档位：

| 线程 | 建议档位 |
|---|---|
| 控制环（1kHz） | `HIGH` 或 `REALTIME` |
| 通信解析（CAN/UART 消费） | `MEDIUM` |
| 在线检测 / 状态上报 | `LOW` |
| 日志 / 终端 | `LOW` 或 `IDLE` |

或者用 `Timer::CreateTask`（毫秒级，跑在 `Timer` 管理线程里）—— 但**控制环建议用独立线程 + `SleepUntil`**，可控性更好。

### 6.10 看门狗

```cpp
STM32Watchdog iwdg(&hiwdg, 1000, 250);   // 超时 1s，喂狗间隔 250ms
iwdg.Feed();
auto h = LibXR::Timer::CreateTask(iwdg.TaskFun, static_cast<LibXR::Watchdog*>(&iwdg), 250);
LibXR::Timer::Add(h);  LibXR::Timer::Start(h);
```
**坑**：`Watchdog` 的自动喂狗取决于公开成员 `auto_feed_`（**默认 `false`**）和 `auto_feed_interval_ms`，光 `SetConfig()` 不会自动喂。要么按上面用 `TaskFun` 周期喂，要么自己起线程用 `ThreadFun`。
另外：**CubeMX 的 `MX_IWDG_Init()` 一旦调用就打开了看门狗且无法关闭**（只能靠复位），官方建议在 CubeMX 里关掉它的生成。

---

## 7. 从 `25_OmniInfantry` 迁移对照表

这张表把前面几轮在旧工程里查出的结构性问题，逐条对到 LibXR 的解法上：

| # | 旧工程问题（已实测确认） | LibXR 解法 |
|---|---|---|
| 1 | CAN 驱动 `#include "gimbalc.hpp"/"MotorC.hpp"`，ISR 里直接调 7 个应用电机对象 | `CAN::Register(cb, type, mode, start, end)` 回调表；驱动只依赖抽象 `CAN` 基类，**不 include 应用头** |
| 2 | 0x401 一帧 8 字节由 **5 个函数**分别写；模式字节 4 个取值散在 3 个函数 | `CAN::ClassicPack` 结构体 + 单一打包函数，`can.AddMessage(pack)` |
| 3 | ID 只在 `CanReg[]` 表里，应用用**魔数下标** `CanReg[6]/[7]/[13]` | ID 是显式常量/协议头文件里的字段；过滤用 `FilterMode::ID_RANGE` |
| 4 | ISR 解析协议并直写全局，任务直读 → `refereeMsg` 撕裂、`autoaimflag` 丢更新 | 回调只 `Push` 到 `SPSCQueue`；线程消费。状态跨上下文用 `Topic::PublishFromCallback(data, in_isr)` + `QueuedSubscriber` |
| 5 | 手搓 `__HAL_UART_ENABLE_IT(UART_IT_IDLE)` + 手查标志 + `HAL_UART_DMAStop` + 手工复位 DMA 计数器 + 重新武装；还撞出 1 字节缓冲区越界 | `STM32UART` 构造即 `HAL_UARTEx_ReceiveToIdle_DMA` + 循环 DMA + 位置差环形缓冲，**全自动** |
| 6 | `it.c` 里手工插入 3 个用户函数 + 在 `usart.h` 手写 C 声明（重生成即断链） | 驱动内部处理中断；用户只写回调，`Core/` 与 `User/` 彻底解耦 |
| 7 | 无 online 超时（云台 0 套，底盘 4 套且 2 写者） | 用 `Timer` + `Flag`/`Thread::GetTime()` 自己做；或统一到一个 `Health` 结构 |
| 8 | 参数硬编码在 `Yaw_param.cpp`/`Pitch_param.cpp`，靠**注释切换**（13 处 / 25 处被注释） | `Database::Key<T>` 存盘 + `Terminal` 命令在线改；**一套代码一套参数，不再注释切换** |
| 9 | 在线调参链路写了一半（`Debug_Param()` 7 处调用全注释） | `Terminal`（命令 = RamFS EXEC 文件）+ `Database`（保存）一次做完 |
| 10 | 2 写者竞态：`Chassis_mode`（ISR vs 任务）、`round_cnt`（驱动 ISR 增减 vs 任务清零）、`autoaimflag`（USB ISR 置位 vs 任务清位） | `Topic` 单一发布者 / `Flag::Atomic` / `LockFreePool`；状态所有权写进类型 |
| 11 | 控制环优先级 = `osPriorityIdle`（与空闲任务同级） | `Thread::Priority::HIGH/REALTIME` |
| 12 | 驱动层承载机械语义（`Motor_measure_t` + `round_cnt` 在 `bsp_can.cpp`） | 驱动层只给字节/帧；型号表 + 解析放 `motor` 命名空间（见 6.3） |
| 13 | `struct_typedef.h` 住在 `Tasks/INSTask/`，被 10 个底层文件 include | LibXR 统一用 `libxr_def.hpp`，不存在任务层反向依赖 |
| 14 | CAN 溢出（`FOVR0`）无人处理，静默丢帧 | `CAN::ErrorState` + 订阅 `Type::ERROR` 做诊断/保护 |
| 15 | 无单元测试；改动只能上板验证 | LibXR `test/` 支持 Linux host 编译 + `ctest`（`-DLIBXR_TEST_BUILD=ON`），控制算法可以先在 PC 上测 |
| 16 | 手工 `sizeof`/字节序宏 + 两块板各写一份协议 | `Topic` + `Packet`（自带长度/CRC/时间戳），协议结构体放公共头 |

---

## 8. 陷阱清单

**A. 构建/工程**

1. `app_main()` **必须**在 `StartDefaultTask`（或其他已启动的任务）里调用，且**永不返回** —— 返回后所有外设对象析构、资源释放，再访问就崩。
2. FreeRTOS 下要把 CubeMX 初始线程栈**调大**（本工程现在是 128，太小）。
3. `app_main()` 里的对象是**函数内的栈/静态对象**：它的生命周期取决于你放在哪个作用域。要跨线程用就放到 `User Code Begin 1`（文件级）或全局。
4. 只在 `/* User Code Begin/End */` 里写代码；`.config.yaml` 别手改，改 `.ioc`。
5. 想改 `libxr_config.yaml` 的外设参数，**必须重跑生成命令**才生效。
6. 用纯 gcc 或纯 starm-clang，**别用 Hybrid 模式**（clangd 会拿到垃圾编译参数）。
7. FreeRTOS 的 `configUSE_MUTEXES` 必须为 1（`Mutex` 依赖它）。
8. 链接报 `ob` 错 → 加 `list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)`（本工程已有）。
9. `XROBOT_MODULES_DIR` 必须在 `add_subdirectory(libxr)` **之前**设置。
10. 建议加 `LIBXR_DEFAULT_SCALAR=float`（F407 的 FPU 只有单精度）。

**B. 运行时**

11. **`BLOCK` 操作绝不能进 ISR**（`Operation(Semaphore&)` 那条路）。
12. `Mutex` 不能在 ISR 里 Lock/Unlock。
13. `Callback::Create()`、`Timer::CreateTask()`、`Thread::Create()`、`Topic::CreateTopic()`、`Register()` **内部有 `new`** → 只在初始化期调用。
14. `CAM::Register` 回调里拿到的 `pack` 是**只读引用**，不能存下来异步用。
15. `QueuedSubscriber` 队满是**丢包不阻塞**；队列长度按最坏延迟算。
16. `ASyncSubscriber` 取走数据后回到 IDLE，**不重新 `StartWaiting()` 就永远收不到下一条**。
17. `Semaphore::Wait` 超时是**脱钩不是取消**，迟到完成不会算给已超时的调用方。
18. `Watchdog` 的 `auto_feed_` 默认 `false`，光设 config 不会自动喂。
19. `Timer` 回调签名**没有 `in_isr`**（跑在线程里）；毫秒精度，没有微秒定时器。
20. 微秒延时只能 `Timebase::DelayMicroseconds()`（**忙等**，不要在低优先级线程里长等）。
21. `Topic` **不缓存最近一条消息**（没有 `DumpData()`）；要"最新值"语义就自己用 `SyncSubscriber` + 本地变量。
22. Logger 别在 1kHz 中断里打；等级不够的宏会在编译期被移除，但够等级的开销是实打实的。
23. `Kinematic::Joint` 构造、`EndPoint::CalcBackward()` 首次调用**会分配** → 初始化期建好对象。
24. `Transform` 的 `operator-()` 是**逆变换**，不是分量取负。
25. `Quaternion` 默认是单位四元数、`RotationMatrix` 默认是单位阵（不是零）。
26. `EulerAngle::ToQuaternion()` / `ToRotationMatrix()` 默认 **ZYX**；对顺序敏感时显式写 `...ZYX()`。

**C. 不存在的名字（别照抄旧资料）**

| 常见误记 | 实际 |
|---|---|
| `GPIO::Set()` / `Toggle()` | 只有 `Read()` / `Write(bool)` |
| `CAN::Send()` | 是 `AddMessage(pack)` |
| `I2C::Transfer()` | 只有 `Read/Write/MemRead/MemWrite` |
| SPI 片选接口 | **没有**，需外部 GPIO 控制 CS |
| `Thread::SleepMs/SleepUs` | `Sleep(ms)` / `SleepUntil()` / `Timebase::DelayMicroseconds()` |
| `Mutex::ScopedLock` | 只有 `Mutex::LockGuard` |
| `MicrosecondTimer` / `MillisecondTimer` / `Time::Now()` | 都不存在 |
| `Topic::DumpData()` | 已移除 |
| `Terminal::Register()` | 不存在，命令 = RamFS 的 EXEC 文件 |
| `LibXR::USB` 类 | 不存在，USB 在 XRUSB 协议栈里 |
| `libxr_thread.hpp` / `libxr_uart.hpp` / `libxr_can.hpp` | 不存在；是 `thread.hpp` / `src/driver/uart.hpp` 等 |
| 驱动继承 `ReadPort`/`WritePort` | **没有**，是组合 |

---

## 9. 参考资料索引

本轮抓取/整理出的原始资料（都在 `C:\Users\13027\Desktop\infantry\` 下）：

| 文件 | 内容 | 体量 |
|---|---|---|
| `LibXR_XRobot_操作手册.md` | 环境配置（8 平台）· 代码生成（逐外设规则）· 项目管理（XRobot 全命令）· 性能实测数据 | ~106 KB |
| `LibXR_XRobot_调试_XRUSB_进阶编程_参考手册.md` | 调试接口（SWD/DAPLink）· XRUSB 协议栈（CDC/HID/UAC/GSUSB/DFU 全类）· 进阶编程（IO 语义/ISR 边界/Topic 设计） | ~125 KB |
| `libxr-docs/driver.md` | 驱动层全 API + IO 抽象关系总表 | ~80 KB |
| `libxr-docs/system.md` | OS 抽象层（含源码交叉验证） | ~50 KB |
| `libxr-docs/middleware.md` | 中间件全 API | ~46 KB |
| `libxr-docs/structure.md` | 数据结构全 API | ~36 KB |
| `libxr-docs/utils.md` | 数学与工具全 API | ~32 KB |
| 本文件 | 面向本工程的**整合开发文档** | — |

官方入口：
- 文档站 <https://xrobot.work/docs/intro>
- 类文档 <https://jiu-xiao.github.io/libxr/>
- 仓库 <https://github.com/Jiu-xiao/libxr>（本工程 submodule 指向 gitee 镜像）
- 例程仓库 <https://github.com/xrobot-org>（内含 RM 队伍实战工程）

---

## 附录 A：官方文档缺口（避免你找半天）

1. **没有"选择编译哪个 app / 多 app"的官方机制**。只能自己用多份 `xrobot.yaml` + `xrobot_gen_main --config/--output` 生成不同入口，再配多个 CMake target / preset。
2. **消息系统（Topic）没有性能数值**，只指向外部基准仓库。
3. **单元测试在文档站上完全没有章节**（但仓库里有完整的 `test/`，用 `-DLIBXR_TEST_BUILD=ON` 在 Linux 上跑）。
4. **XRUSB 只文档化设备侧**，主机侧无稳定公开栈。
5. **`debug` 章节只讲 SWD/DAPLink**（把 MCU 做成调试探针），不讲"怎么调试自己的固件"。
6. **外设页普遍声明"生成器不管策略"**：CAN 过滤器/FIFO、ADC 时钟、MPU 策略等要回 CubeMX/HAL 侧处理。
7. 官方未给出 `libxr` / `xrobot` 包的具体版本号要求，只有 C++20 + Python 3。

## 附录 B：本轮核查中被证伪的说法

| 说法 | 实际情况 |
|---|---|
| `HAL_CAN_RxFifo0MsgPendingCallback` 类和 `HAL_UARTEx_RxEventCallback` 属于同一套"回调体系" | 前者由 CAN 中断触发（每帧）、后者由 UART IDLE 或 DMA HT/TC 触发（每批），**两者调用点分别在不同中断向量**，处理机制完全不同 |
| LibXR 的驱动继承 `ReadPort`/`WritePort` | **没有任何驱动继承**，UART 是组合（公开成员 `read_port_`/`write_port_`） |
| `STM32CAN` 需要手动调 `Init()` | 构造函数里**已经调了** `Init()`（配过滤器 + 启 CAN + 开 FIFO0 中断） |
| `STM32UART` 需要手动开 IDLE 中断 / 重装 DMA | 构造函数里**已经调了** `SetRxDMA()` → `HAL_UARTEx_ReceiveToIdle_DMA` + 强制 `DMA_CIRCULAR` |
| `Topic` 有 latest 缓存 / 用 `LockFreeQueue` | 都已移除，现在无缓存 + `SPSCQueue` |
| 旧工程 `25_OmniInfantry` 是 LibXR 工程 | 是 CubeMX + 经典 `USB_DEVICE` 库的工程，grep `Topic::`/`Terminal`/`XR_LOG` 零命中 —— 与 LibXR 无关 |

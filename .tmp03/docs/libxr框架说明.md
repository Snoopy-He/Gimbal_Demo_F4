# LibXR 框架说明（INFANTRY01 实测版）

> 这份文档写给"要在这个工程里加功能的人"。所有断言都带出处：`文件:行号`。
> 标注约定：**✅** = 逐行读过源码；**📖** = 官方 README 原文；**⚠️** = 本工程实测踩过的坑。

---

## 先读这一段：LibXR 到底是干嘛的（大白话）

**一句话：它是给 STM32 这类板子写 C++ 的一套"底座"，把你以前必须自己写的脏活包好了。**

以前裸写（CubeMX + FreeRTOS + HAL），这些活都得你自己干：

| 你要干的事 | 裸写怎么做 | LibXR 怎么做 |
|---|---|---|
| 建一条任务 | `osThreadDef` / `xTaskCreate`，栈按**字**算（容易算错 4 倍） | `LibXR::Thread::Create(..., 2048 /*字节*/, Priority::HIGH)`，优先级只有 5 档、统一 |
| 每 20ms 干件事 | 要么单开一个任务，要么自己数 tick | `LibXR::Timer::CreateTask(fn, arg, 20)` —— **一条线程跑所有定时回调**，1ms 精度，不用为每个定时器开任务 |
| 任务之间传数据 | 全局变量 + `volatile` + 自己防撕裂 | `Topic` 发布订阅，还能从 CAN 中断里直接发（`PublishFromCallback`） |
| 找硬件 | `extern CAN_HandleTypeDef hcan1;` 到处 include HAL | `hw.FindOrExit<LibXR::CAN>({"can1"})` —— "别名 → 对象"的地址簿 |
| 串口命令 | 自己写 `if (strcmp(cmd, "go") == 0) ...` | `RamFS` 挂一个"命令文件"，`Terminal` 自动解析（命令就是文件） |
| 打日志 | 自己 `printf` 到串口 | `XR_LOG_ERROR("...")`，自带等级、文件名、行号，直接打 STDIO |
| 换芯片 / 换系统 | 基本要重写 | 业务代码不动，只改 `LIBXR_SYSTEM`（FreeRTOS / ThreadX / Linux / 裸机 / WebAssembly 都支持） |

**它替你干的就这七类**：① 建任务 ② 周期任务 ③ 跨任务通信 ④ 找硬件 ⑤ 接中断 ⑥ 终端命令 ⑦ 日志/参数。
外加一堆算法件（PID、CRC、运动学、坐标变换）和各外设的驱动接口（CAN / UART / SPI / I2C / ADC / PWM / Flash…，
芯片相关的那层由 `stm32_*.hpp` 实现）。

**它不干的事（这点最容易误解）**：

- **它自己不建任何任务**。上层那套模块框架（XRobot）就是一个循环：
  `while (true) { appmgr.MonitorAll(); Thread::Sleep(monitor_sleep_ms); }` —— 挨个调模块的 `OnMonitor()`，
  **连执行顺序都不保证**（`application.hpp:67` 的原话）。
- **开不开线程、开几条、给多少优先级和栈，全是你的决定**。所以你工程里那 3 条线程（`boot` / `control` / `module`）
  加上模块自建的那 1 条（`can_manager`），**是我们的设计，不是框架的规定**。
- 它不认识"电机"、不知道 PID 该怎么调 —— 业务逻辑一行都不是它写的。

**一句话收尾**：LibXR 把"建任务、管周期、跨任务通信、找硬件、接中断、开终端、打日志"统一成一套跨平台 API，
于是你在 STM32 上只需要写业务逻辑和模块。**你这个工程实际只用到它的一小半**：
`Thread` / `Timer`、`Topic` + 队列订阅者、`HardwareContainer`、`RamFS` + `Terminal`、`Logger`、`PID`，
以及 `stm32_can` / `stm32_uart` / `stm32_timebase` / `stm32_watchdog` 这几个驱动；
**没用到的**有 `Database`（参数持久化，我们故意不用）、USB 协议栈、网络驱动、Eigen 那一批。

---

## 0. 取材与可信度声明

**一手来源（本地，可自行复核）**

| # | 来源 | 说明 |
|---|---|---|
| 1 | `Middlewares/Third_Party/LibXR/` | LibXR **v5.2.4** 源码（submodule），框架本体 |
| 2 | `site-packages/xrobot-0.3.1.dist-info/METADATA` | **官方 README 原文**（32 KB），XRobot 工具链 |
| 3 | `site-packages/libxr-5.2.4.dist-info/METADATA` | **官方 README 原文**（24 KB），LibXR + 生成器 |
| 4 | `site-packages/xrobot/GenerateMain.py`、`site-packages/libxr/GeneratorCodeSTM32.py` | 官方**生成器源码**（生成什么、怎么生成，看这里最准） |
| 5 | `User/app_main.cpp`、`User/xrobot_main.hpp` | 官方生成器的**实际产物** |

**不可用**：`xrobot.work` 等外网文档站 —— 本环境的网页抓取被网络策略全域拦截（实测 `example.com` 同样报
`resolves to a non-public IP address`）。所以本文的"官方"= 官方源码 + 官方 PyPI README + 官方生成器产物，
**不含** xrobot.work 正文页。若你要用正文页核对，请把段落贴进来，我按本文条目逐条对。

**特别注意**：`docs/libxr开发文档.md`、`docs/骨架说明.md`、`框架说明.md` 是**本工程自己写的**，
不是官方文档；本文凡引用它们都会注明。

---

## 1. 分层与组件清单（目录即真相）

实测目录：`Middlewares/Third_Party/LibXR/`

| 层 | 目录 | 组件 |
|---|---|---|
| **System**（跨平台原语，6 份平台实现） | `src/system/` + `system/{freertos,threadx,linux,none,webasm,webots}/` | `Thread` `Timer` `Semaphore` `Mutex` `ASync` |
| **Structure** | `src/structure/` | `Queue`（SPSC/MPMC/basic）`List` `Stack` `RBTree(rbt)` `LockFreeList` `ObjectPool` `DoubleBuffer` |
| **Core** | `src/core/` | `assert`（`ASSERT`/`REQUIRE`）`print`（`STDIO::Printf` 编译期格式串）`rw`（`ReadPort`/`WritePort`/`Port`）`time` `mem` `string` `cb`（`Callback`）`type` `pipe` `color` |
| **Middleware** | `src/middleware/` | `app_framework`（`Application`/`ApplicationManager`/`HardwareContainer`）`message`（`Topic` + 4 种订阅者 + `Server`/`Packet`）`ramfs` `terminal` `database`（`raw`/`raw_sequential`）`logger` `event` |
| **Driver**（接口） | `src/driver/` | `adc` `dac` `can` `flash` `gpio` `i2c` `power` `pwm` `spi` `timebase` `uart` `watchdog` + `usb/*`（CDC/HID/DFU/DAP/gs_usb/UAC…）+ `debug/*`（SWD/JTAG）+ `net/*` |
| **平台驱动** | `driver/st/` | `stm32_{adc,can,canfd,dac,flash,gpio,i2c,power,pwm,spi,timebase,uart,usb_dev,watchdog}.hpp`（本工程用到的那批） |
| **Utils** | `src/utils/` | `pid` `flag` `cycle_value` `crc` `float_encoder` `kinematic` `transform` `inertia` |
| **XRobot 模块** | `Modules/`（本工程） | `DJIMotor` `CanManager` —— 注意**它们不在 LibXR 里**，是团队模块 |

平台能力矩阵（📖 LibXR README）：`Thread/Timer/Semaphore/Mutex/Queue/ASync` 在 None / FreeRTOS / ThreadX /
Linux / Webots / WASM 上**全部 ✅**；换平台只改 `LIBXR_SYSTEM`（📖 libxr METADATA:449-452 自动检测
`Core/Inc/FreeRTOSConfig.h` → `LIBXR_SYSTEM=FreeRTOS`）。

---

## 2. 启动与初始化链（顺序不能变）

### 2.1 官方对 `app_main()` 的硬要求

📖 `libxr` METADATA:576-582 原文给了一张表：

| 工程类型 | `app_main()` 放哪 |
|---|---|
| 🟢 裸机 | `main()` 函数末尾 |
| 🔵 FreeRTOS | **线程入口（Thread entry function）** |

外加两条隐含要求（源码可证）：
- **永不返回** —— `app_main` 里建的对象/线程都是长期活着的；
- **宿主线程的栈要够** —— `RamFS`、`Terminal`、外设对象、模块构造全在它的栈上。

### 2.2 生成物 `app_main.cpp` 做了什么（本工程实例）

```cpp
STM32TimerTimebase timebase(&htim10);   // ① 时间基准（官方强烈推荐 TIM6/TIM7，📖 libxr METADATA:508）
PlatformInit(2, 2048);                  // ② 设 "libxr timer 线程" 的优先级=2 / 栈=2048 字节
STM32PowerManager power_manager;
STM32UART usart1/usart6;  STM32CAN can1/can2;  STM32Watchdog iwdg(&hiwdg, 512, 250);
STDIO::read_ = usart1.read_port_;  STDIO::write_ = usart1.write_port_;   // ③ 终端串口（terminal_source）
RamFS ramfs("XRobot");  Terminal<32,32,5,5> terminal(ramfs);             // ④ 调试终端
Timer::CreateTask(terminal.TaskFun, ...);  Timer::CreateTask(iwdg.TaskFun, ...);
LibXR::HardwareContainer peripherals{ Entry<...>({obj, {"alias"}}), ... }; // ⑤ 别名地址簿
/* User Code Begin 3 */  boot::Init(peripherals);  /* User Code End 3 */    // ⑥ 交给本工程
```

**顺序为什么不能变**：
1. **Timebase 必须最先** —— `Thread::Sleep`、`MillisecondTimestamp`、`SleepUntil` 全依赖它；
2. `PlatformInit` 要在任何 `Timer::Add` 之前 —— 它写的是 `Timer::priority_` / `Timer::stack_depth_`（✅ `system/freertos/libxr_system.cpp:23-32`）；
3. **`HardwareContainer` 必须在模块构造之前** —— 模块构造期就要用它按别名取硬件；
4. `app_main` 里所有 `Create*` 都**只允许调用一次**（内部有 `new`，见 §3.4）。

### 2.3 本工程的偏离（有意为之）

官方默认 User Code 3 就一行 `XRobotMain(peripherals);`（✅ `libxr/GeneratorCodeSTM32.py` 的 `--xrobot` 分支：
`user_code_def_3 = '  XRobotMain(peripherals);\n'`）。本工程把它**换成了** `boot::Init(peripherals);`：

- `boot_start()` 在 `Core/Src/freertos.c` 的 `USER CODE BEGIN RTOS_THREADS` 里被调用，用 LibXR 建一条
  **8192 字节 / HIGH 的 boot 线程**，`app_main()` 跑在这条线程上（不是 CubeMX 的 `defaultTask`）；
- CubeMX 的 `defaultTask` 保持 `osThreadDef(..., 128)` 空占位（函数体只有 `osDelay(1)`）；
- `XRobotMain` 改由 `kTasks[]` 里那条 `module` 线程调用。

理由（3 条，都是本工程的设计判断，不是官方规定）：
1. 1kHz 控制环不能被"模块巡检循环"拖累（官方模型里两者同任务、顺序执行）；
2. 控制环需要一个能被看门狗互锁**独立监视**的心跳（`g_ctrl_alive_ms`）；
3. `defaultTask` 不进主链 ⇒ 不受 `.ioc`/CubeMX 重新生成把栈写回 128 的影响。

---

## 3. 任务实现逻辑（核心）

### 3.1 `LibXR::Thread` = `xTaskCreate()` 的薄封装 ✅ `system/freertos/thread.hpp:64-100`

```cpp
template <typename ArgType>
void Create(ArgType arg, void (*function)(ArgType arg), const char *name,
            size_t stack_depth, Thread::Priority priority)
{
  ASSERT(configMAX_PRIORITIES >= 6);                 // :68  优先级档位够不够
  class ThreadBlock { ... static void Port(void *arg) {
      ThreadBlock *block = static_cast<ThreadBlock *>(arg);
      block->fun_(block->arg_);
      delete block;                                  // :79  ← 线程体返回后只 self-delete
  } ... };
  auto block = new ThreadBlock(function, arg);        // :86  new → pvPortMalloc（FreeRTOS 堆）
  uint32_t stack_size = stack_depth / 4;              // :88  ★ 字节 → 字
  if (stack_depth % 4 != 0) stack_size += 1;          // :90  向上取整
  auto ans = xTaskCreate(block->Port, name, stack_size, block,
                         static_cast<uint32_t>(priority), &thread_handle_);  // :95
  ASSERT(ans == pdPASS);                              // :99
}
```

**四条必须记住的性质**

| # | 性质 | 依据 |
|---|---|---|
| 1 | **`stack_depth` 单位是「字节」**，内部 `/4` 才给 `xTaskCreate`（它要「字」） | ✅ `:52` 注释 + `:88` |
| 2 | 优先级是 LibXR 的 **5 档**，值直接进 FreeRTOS：`IDLE=0`、`LOW=STEP`、`MEDIUM=2·STEP`、`HIGH=3·STEP`、`REALTIME=4·STEP`，`STEP=(configMAX_PRIORITIES-1)/5` | ✅ `:7`、`:22-30` |
| 3 | ⚠️ **线程体绝不能返回** —— `Port()` 返回前**没有 `vTaskDelete(NULL)`**，FreeRTOS 规定任务函数不得返回 | ✅ `:75-80` |
| 4 | 每个线程额外吃一次 `new`（ThreadBlock）+ 一个 TCB（`xTaskCreate` 内部） | ✅ `:86` |

本工程 `configMAX_PRIORITIES = 7` ⇒ `STEP = 1` ⇒ 实际映射 **0 / 1 / 2 / 3 / 4**，5 与 6 到不了（就是
`tasks.cpp` 注释里写的"★ 禁止使用"）。**CubeMX 的 `osThreadDef(..., 128)` 里的 128 是「字」=512 字节**，
同一个数字在两边差 4 倍。

其它线程 API（✅ `:107-165`）：`Sleep(ms)`（= `vTaskDelay`）、`SleepUntil(&last, ms)`（= `vTaskDelayUntil`，
**追帧**用，`task::Loop` 的掉拍统计就建立在这上面）、`Yield()`（`portYIELD`）、`GetTime()`
（`static_cast<uint32_t>(Timebase::GetMilliseconds())`）、`Current()`。

### 3.2 `LibXR::Timer` = "一条线程 + 1 ms 刷新" ✅ `src/system/timer.hpp` + `timer.cpp`

```cpp
// timer.cpp:17-25 —— 这就是 Timer 的全部调度逻辑
void Timer::RefreshThreadFunction(void*) {
  MillisecondTimestamp time = Thread::GetTime();
  while (true) { Timer::Refresh(); Thread::SleepUntil(time, 1); }   // ① 每 1 ms 刷一次
}
// timer.cpp:57-75 —— 每个任务就是一个计数器
block.count_++;
if (block.count_ >= block.cycle_) { block.count_ = 0; block.Run(); }
```

**结论**：`Timer` **不建任务**，所有回调挂在**同一个 `libxr_timer_task` 线程**上，分辨率 **1 ms**、抖动 ≤1 ms。

| API | 签名 | 说明 |
|---|---|---|
| `Timer::CreateTask` | `template<ArgType> TimerHandle CreateTask(void(*fun)(ArgType), ArgType arg, uint32_t cycle_ms)` | `cycle>0` 否则 ASSERT（✅ `timer.hpp:66-94`）；内部 `new` |
| `Timer::Add(handle)` | | 挂进链表；**第一次 Add 时创建 timer 线程**（✅ `timer.cpp:27-41`） |
| `Timer::Start/Stop(handle)` | | 置 `enable_`（✅ `timer.cpp:7-9`） |
| `Timer::SetCycle(handle, ms)` | | 改周期（✅ `timer.cpp:11-15`） |

回调签名 **`void(*)(ArgType)`，没有 dt**（低频任务本来也不需要）。

⚠️ **兜底路径坑**：若 `Refresh()` 在第一次 `Add()` 之前被调用（例如从 idle 钩子进），它会用
**512 字节 / HIGH** 建 timer 线程（✅ `timer.cpp:49-54`），而不是 `PlatformInit` 配的值 ——
所以别让 `RefreshTimerInIdle()` 抢在 `Add()` 前面跑。

### 3.3 同步原语

| 原语 | API | 关键约束 |
|---|---|---|
| `Semaphore` | `Semaphore(init_count=0)`、`Post()`、`PostFromCallback(bool in_isr)`、`Wait(timeout=UINT32_MAX)`、`Value()` ✅ `src/system/semaphore.hpp:37-101` | ISR 里只能用 `PostFromCallback` |
| `Mutex` | `Lock()`、`TryLock()`（占用时返回 `ErrorCode::BUSY`）、`Unlock()`、`LockGuard`（RAII）✅ `src/system/mutex.hpp:38-82` | **不能在 ISR 里用**（互斥量在中断里拿不了）；本工程 `msg::Center` 的 `error` 主题带 mutex，就是被这条坑过 |
| `ASync` | `ASync(stack_depth, priority)`（**自建线程**）✅ `system/freertos/async.cpp:9`；`AssignJob(Job)`、`AssignJobFromCallback(job, in_isr)`、`GetStatus()`（READY/BUSY/DONE）✅ `src/system/async.hpp:44-138` | 适合"ISR 里派活、线程里干活" |

### 3.4 内存模型：所有东西都从 FreeRTOS 堆里出

`FreeRTOSConfig.h` 注释（本工程）：LibXR 的线程栈、Topic 节点、Callback、Terminal… **全部走 `pvPortMalloc`**，
即 `heap_4` 的 `configTOTAL_HEAP_SIZE`（本工程 `#undef` 后改成 **49152 = 48 KB**）。

**本工程的堆账（预算表）**

| 消费者 | 字节 |
|---|---|
| `boot` 线程栈 | 8192 |
| `control` 线程栈 | 2048 |
| `module` 线程栈 | 4096 |
| `can_manager` 线程栈（模块自建） | 2048 |
| `libxr_timer_task` 线程栈 | 2048 |
| CubeMX `defaultTask`（128 字） | 512 |
| idle（`configMINIMAL_STACK_SIZE` = 128 字） | 512 |
| TCB × 7 + ThreadBlock × 5 ≈ | ~800 |
| **小计** | **≈ 20.2 KB / 48 KB** |

余下 ~28 KB 给 Topic/订阅者块/Callback/RamFS 文件/锁与链表节点。**再加线程前先算这笔账**，
并且 `xTaskCreate`/`new` 失败不会优雅报错（`ASSERT` 直接进 fatal 循环）。

---

## 4. 消息与数据通路（Middleware / message）

### 4.1 `Topic` 与 `Domain`

`Topic::CreateTopic<Data>(name, domain, multi_publisher)` 是**「创建或查找」**语义（✅ `topic.cpp`）：

```cpp
// topic.cpp:197  先按名字找
topic = Find(name, domain);
// topic.cpp:137-139  找到就复用，并断言契约完全一致
ASSERT(topic->data_.payload_type_id == payload_type_id);
ASSERT(topic->data_.payload_size    == payload_size);
ASSERT(topic->data_.payload_alignment == payload_alignment);
// topic.cpp:151  找不到才新建
```

- **类型/大小/对齐必须完全一致**，否则启动期直接 `ASSERT`（这很好：配置错误当场暴露）；
- ⚠️ **但名字拼错不会报错**：会新建一个没人发布的空 topic，表现为"永远收不到数据"。
  （`driver/axis.hpp` 里那句"找不到同名 topic 会立刻 ASSERT"是**说反了** —— 会 ASSERT 的是类型不匹配。）
- `domain` 不传 = `nullptr` → 全局缺省域；**发布方和订阅方必须落到同一个域**，否则永远收不到。

### 4.2 ⚠️ 四种订阅者的**接收语义**（本工程最贵的一课）

| 订阅者 | 什么时候收到数据 | 依据 |
|---|---|---|
| `SyncSubscriber` | **只在"发布那一刻正好有一个 `Wait()` 挂在等待里"时**才拷贝 payload 并 post；没人在等 ⇒ **整帧丢弃，连拷贝都不做** | ✅ `message/publish.cpp:20-30`（`if (!wake_waiter) break;`） |
| `ASyncSubscriber` | 仅当 `state == WAITING`（即你先调了 `Wait()` 挂起）才拷贝，拷贝后置 `DATA_READY` | ✅ `publish.cpp:46-51` |
| `QueuedSubscriber` | **每次发布都无条件入队**（`queue->PushBytes`）；队满则**丢弃这次发布**、不阻塞 | ✅ `subscriber/queue.hpp:93-96`、`:58-61` |
| `Callback` | 每次发布都执行回调（**在 ISR 上下文里也执行**，`in_isr` 会传进来） | ✅ `publish.cpp:60-64` |

**踩坑记录（本工程实测）**：`Axis` 原来用 `SyncSubscriber` + 控制环里 `Wait(0)` 取反馈。
`Wait(0)` 是非阻塞 take（✅ `subscriber/sync.hpp:151` → `Semaphore::Wait(0)`），它把 `wait_state` 置成
`WAITING` 只维持**微秒级**，与 1kHz 的 CAN 中断撞上的概率极低 ⇒ 现象是
**`fb` 偶尔才更新一帧、`online` 在 0/1 之间乱跳**，`Axis::Update` 大部分周期走"离线保护"（`pid_.Reset()` + 发 0），
于是敲了 `go` 电机也几乎不出力。**改用 `QueuedSubscriber` 后 `online` 10/10 稳定为 1。**
（同类写法在改造前的遥控通路上也有过 —— `g_sub_rc->Wait(0)`。）

**选型表**

| 你要的语义 | 用哪个 |
|---|---|
| 每周期取**最新值**（控制反馈、传感器） | `QueuedSubscriber` + 每周期排空取最后一帧 |
| 收到就要立刻处理、能在 ISR 里跑 | `Callback` |
| 严格"等一条消息"（生产者-消费者握手） | `SyncSubscriber` + **阻塞** `Wait(timeout)` |
| 不能丢帧、要逐帧处理 | `QueuedSubscriber`（深度按发布率×最长处理时间估） |

### 4.3 ISR 规则（两条）

1. **ISR 里只能 `PublishFromCallback(data, true)`**；`Publish()` 是线程上下文接口。
2. ⚠️ **`multi_publisher = true` 的主题 + `PublishFromCallback` ⇒ 无条件 `ASSERT`**：
   多发布者主题带 mutex，而 `PublishFromCallback` 走 `LockFromCallback()`，拿不了锁就
   `ASSERT(false)` → `libxr_fatal_error()`，**调用线程永久停在 fatal 循环里**（串口还会被刷满）。
   本工程 `msg::Center` 的 `error` 主题就是这种主题：**只能在线程上下文里 `Publish`**
   （所以 `tasks.cpp` 里是"控制环置标志 → health 任务去发"）。

### 4.4 payload 契约

payload 必须 **trivially copyable** —— `Topic`、`SPSCQueue`、`Database` 都是按字节 memcpy 的。
本工程在 `msg/` 那层（现已删除）用 `static_assert(std::is_trivially_copyable_v<T>)` 把契约钉死过，值得恢复这个习惯。

---

## 5. 硬件层与中断接缝

### 5.1 `HardwareContainer`（别名地址簿）✅ `src/middleware/app_framework/hardware.hpp:86-133`

| API | 行为 |
|---|---|
| `Find<T>(alias)` / `Find<T>({a,b})` | 按别名找，**类型必须是 `T`**；找不到返回 `nullptr` |
| `FindOrExit<T>({...})` | 同上，但找不到 → `REQUIRE` 失败 → **fatal** |
| `Register<T>(Entry<T>{obj, {"alias"}})` | 存"类型擦除指针 + `TypeID::GetID<T>()`"，**每个别名一条记录** |

⚠️ **类型必须与注册时完全一致**：生成物注册的是基类（如 `Entry<LibXR::Watchdog>`），
你就要查基类（`FindOrExit<LibXR::Watchdog>({"iwdg"})`）；写成派生类 `STM32Watchdog` 会查不到 → 启动即 fatal。
这也是好事：业务层不出现平台相关类型。

### 5.2 中断接缝（以 CAN 为例，✅ `Modules/CanManager/CanManager.hpp:305-328`）

```cpp
bus.config.can_controller->Register(
    LibXR::CAN::Callback::Create(&ClassicTrampoline, device));   // 注册即"进中断"
```
- 回调在**中断上下文**执行 → 必须短：解析、拷贝、`PublishFromCallback`，**不要在里面等锁/打印/计算**；
- 本工程的分工：**只有模块碰中断**（CanManager 收帧 → DJIMotor 解析并发布反馈 topic），
  `boot`/`task` 层一次都不进中断上下文。

### 5.3 ⚠️ 串口：交给 `STM32UART` 之后**不许再用裸 HAL**

本工程 `boot.cpp` 有一段用调试器实测定下来的记录：一旦对 `STM32UART` 接管的串口调用
`HAL_UART_Transmit*`，就可能把它的 `gState` 临时置成 `BUSY_TX`，导致数据进"待发半区"但**没有 DMA 在跑**，
TX 完成中断永不到来 ⇒ `HasPending()` 永久为真 ⇒ 之后**每一次 `STDIO::Print*` 都被静默丢弃**（连报错都没有）。
⇒ 串口只能用 `LibXR::STDIO` 或它的 `ReadPort`/`WritePort`。

---

## 6. XRobot 模块层

### 6.1 一个模块是什么

1. **头文件里的 `MODULE MANIFEST V2`** —— 唯一真相源（描述、构造参数、依赖硬件），
   例：`Modules/DJIMotor/DJIMotor.hpp:4-14`、`Modules/CanManager/CanManager.hpp:4-14`；
2. **构造函数 `ModuleName(hw, appmgr, ...)`** —— 构造期就干完初始化：取硬件、建 topic、注册自己
   （`appmgr.Register(*this)`，✅ `CanManager.hpp:269`）；
3. **`void OnMonitor() override`** —— 周期性入口，由 `ApplicationManager::MonitorAll()` 调用
   （✅ `CanManager.hpp:380`）；
4. 需要独立节拍的模块**自己开线程**（✅ `CanManager.hpp:349`：`thread_.Create(this, ThreadEntry,
   "can_manager", task_stack_depth_, task_priority_)`）。**框架不会替你建任务。**

### 6.2 配置与生成

```yaml
# User/xrobot.yaml
global_settings:
  monitor_sleep_ms: 5              # 主循环 Thread::Sleep 的毫秒数（📖 xrobot METADATA:363）
modules:
  - id: motor1                     # 生成出来的 C++ 实例名
    name: DJIMotor                 # 模块类名
    constructor_args:              # 键顺序 = 参数顺序（按字典序），写错静默传错值
      ...
```
生成物 `xrobot_main.hpp`（📖 xrobot METADATA:386-389 + 本工程实际文件）：

```cpp
static void XRobotMain(LibXR::HardwareContainer &hw) {
  using namespace LibXR;
  ApplicationManager appmgr;                     // 模块登记表
  static DJIMotor motor1(hw, appmgr, ...);       // 按 yaml 实例化（函数内 static）
  static CanManager can_manager(hw, appmgr, ...);
  while (true) { appmgr.MonitorAll(); Thread::Sleep(monitor_sleep_ms); }   // 永不返回
}
```
- `MonitorAll()` 只是**遍历链表扇出 `OnMonitor()`**，官方注释明写**不保证模块执行顺序**（✅ `application.hpp:66-79`）；
- 参数 `hw` = 别名地址簿，模块构造期用它取硬件；
- 模块是**函数内 `static`** ⇒ **"谁调用 `XRobotMain`"决定了模块构造的线程上下文**。

### 6.3 ⚠️ 官方 README 提到、但你这版**代码里没有**的东西

📖 `libxr` METADATA:649-650 在介绍 XRobot 时列了 "`ApplicationRunner` / `ThreadManager` 等应用调度器"，
但在 vendored **LibXR 5.2.4 全树 grep 这两个类名 = 0 命中**，`xrobot` 包也只有 Python 生成器。
⇒ 别照着这两个名字写代码；你手上真实存在的是 `Application` / `ApplicationManager` + `LibXR::Thread/Timer`。

---

## 7. 调试与运维设施

| 设施 | 用法 | 注意 |
|---|---|---|
| `STDIO` | `LibXR::STDIO::Printf<"x=%d\r\n">(x)`；`STDIO::read_/write_` 由生成物绑定到 `terminal_source` | 编译期格式串；见 §5.3 的坑 |
| `XR_LOG_*` | `XR_LOG_DEBUG/INFO/PASS/WARN/ERROR(fmt, ...)`（✅ `middleware/logger/macros.hpp:25-73`） | 等级由编译期宏定（本工程 `LIBXR_LOG_LEVEL=4`、`XR_LOG_MESSAGE_MAX_LEN=64`） |
| `RamFS` + `Terminal` | 命令 = 文件：`static LibXR::RamFS::File f = LibXR::RamFS::CreateFile<int*>("motor", CmdMotor, nullptr); ramfs.Add(f);` | 文件对象必须 `static`/长寿命（`RamFS` 存的是引用）；`Terminal<32,32,5,5>` 里那个 5 = **参数个数上限（含命令名）**，超限**静默丢弃** |
| `Database` / Flash | 存在（`middleware/database/`），本工程**故意不用** | F4 单 bank 扇区擦除期间**任何访问 Flash 控制器的指令都会阻塞**，512ms IWDG 下必死（`driver/params.hpp` 有完整实测） |
| `Flag` / `Event` | `utils/flag.hpp`、`middleware/event.hpp` | 跨任务共享标量的轻量同步 |

---

## 8. 调用指令速查

### 8.1 命令行工具（你机器上实际存在的 17 个，✅ `Python311/Scripts/` 实测）

| 命令 | 作用 |
|---|---|
| `xr_cubemx_cfg -d .` | 解析 `.ioc` → 生成 `.config.yaml`（内部还会更新 submodule、生成 app_main、更新 CMake） |
| `xr_cubemx_generate` | 生成/更新 CubeMX 相关代码 |
| `xr_parse_ioc` / `xr_parse` | 解析 `.ioc` / 配置 |
| `xr_gen_code` / `xr_gen_code_stm32` | 生成 `app_main.cpp` 等（`--xrobot` 时 User Code 3 默认 = `XRobotMain(peripherals);`） |
| `xr_stm32_cmake` | 更新 CMake 集成 |
| `xr_stm32_flash` | 烧录（封装工具链） |
| `xr_stm32_toolchain_switch` | 切换工具链 |
| `xrobot_setup` | 一键：拉模块 → 生成 `Modules/*/CMakeLists.txt` → 生成主函数 |
| `xrobot_add_mod` | 加实例到 `User/xrobot.yaml`（读 manifest 自动填参数） |
| `xrobot_create_mod` / `xrobot_init_mod` | 创建模块骨架（带 MANIFEST 的头 + CMake + README） |
| `xrobot_mod_parser --path Modules/Xxx` | 打印模块 manifest（要什么硬件、什么参数） |
| `xrobot_gen_main --config User/xrobot.yaml --output User/xrobot_main.hpp` | **只生成主函数**（本工程改 yaml 后重跑的就是这条） |
| `xrobot_src_man` | 模块源/镜像管理 |

**本工程最常用的三条**（还原式写法）：

```powershell
xr_gen_code_stm32 -i ./.config.yaml -o ./User/app_main.cpp     # CubeMX 配置变了才需要
xrobot_gen_main --config User/xrobot.yaml --output User/xrobot_main.hpp   # xrobot.yaml 变了必须重跑
cmake --preset Debug ; cmake --build --preset Debug            # 或 VS Code 的 Build
```

### 8.2 C++ API 速查（按需求查）

| 我要… | 这样写 | 出处 |
|---|---|---|
| 建一条实时线程 | `LibXR::Thread t; t.Create(arg, Entry, "name", 2048 /*字节*/, LibXR::Thread::Priority::HIGH);` | ✅ `thread.hpp:64` |
| 线程体 | `void Entry(ArgT arg) { LibXR::Loop… while(true) {...} }` —— **绝不 return** | ✅ `thread.hpp:75-80` |
| 周期任务不占线程 | `auto h = LibXR::Timer::CreateTask(fn, arg, 20u); LibXR::Timer::Add(h); LibXR::Timer::Start(h);` | ✅ `timer.hpp:66-116` |
| 睡到下一拍（追帧） | `static LibXR::MillisecondTimestamp t = ...; Thread::SleepUntil(t, period_ms);` | ✅ `thread.hpp:135` |
| 建主题 / 发布 | `auto tp = LibXR::Topic::CreateTopic<MyData>("/name"); MyData d{}; tp.Publish(d);` | ✅ `topic.cpp` |
| 订阅（取最新值） | `LibXR::SPSCQueue<MyData> q(8); LibXR::Topic::QueuedSubscriber sub(tp, q); … while(q.Pop(d)==ErrorCode::OK){}` | ✅ `queue.hpp:85-99` |
| ISR 里发布 | `topic.PublishFromCallback(data, true);`（**不能是 multi_publisher 主题**） | ✅ `publish.cpp` |
| 取硬件 | `hw.FindOrExit<LibXR::CAN>({"can1"})` | ✅ `hardware.hpp:105` |
| 建互斥 / 信号量 | `LibXR::Mutex m; { LibXR::Mutex::LockGuard g(m); ... }` / `LibXR::Semaphore s(0);` | ✅ `mutex.hpp:64-82`、`semaphore.hpp:37` |
| 挂终端命令 | `static auto f = LibXR::RamFS::CreateFile<int*>("cmd", CmdFn, nullptr); ramfs.Add(f);` | 本工程 `tasks.cpp` |
| 打印 | `LibXR::STDIO::Printf<"a=%d b=%.2f\r\n">(a,(double)b);` | 本工程各命令 |

### 8.3 本工程终端命令（USART1 @115200，8N1）

| 命令 | 作用 |
|---|---|
| `ls` | 列出全部命令 |
| `armed` | 看运动闸门（`motion_go=0/1`） |
| `go` / `off` | 放开闸门 / 急停（`off` 会 `DisableAll()`） |
| `motor` | 每台电机：`online / angle(deg) / speed(deg/s) / torque(Nm) / temp(℃)` |
| `axis` | 每根轴：`mode / online / temp / target / fb / out(Nm)` |
| `param` | 打印 PID 参数（就是轴上生效的那份） |
| `set <轴名> <kp\|ki\|kd\|out> <值>` | 在线调参，**只改 RAM、当场生效、不碰 Flash** |
| `loop` | 各周期线程的**掉拍次数**（稳态应为 0） |

---

## 9. 实测坑清单（每条都有证据）

| # | 坑 | 现象 | 结论 |
|---|---|---|---|
| 1 | `SyncSubscriber` + `Wait(0)` | 反馈偶尔才更新、`online` 0/1 乱跳、PID 被离线保护反复打断 | 改 `QueuedSubscriber`（§4.2） |
| 2 | `multi_publisher` 主题 + `PublishFromCallback` | 调用线程永久停在 `topic.cpp:66` 的 fatal 循环 | 只能线程上下文 `Publish` |
| 3 | 裸 HAL 与 `STM32UART` 抢串口 | 所有 `STDIO::Print*` **静默丢弃**，控制环照跑 | 只用 `STDIO`/`ReadPort`/`WritePort`（§5.3） |
| 4 | Flash 擦除 + IWDG | 擦除期间 `ldr FLASH->SR` 永久阻塞、喂不上狗 | 运行期**不做任何 Flash 擦除**（参数不落 Flash） |
| 5 | 栈单位 | CubeMX 是「字」、LibXR 是「字节」，差 4 倍 | 见 §3.1 |
| 6 | 线程体 `return` | FreeRTOS 未定义行为 | 线程体必须 `while(true)`（§3.1） |
| 7 | topic 名字拼错 | **不报错**，新建空 topic → 永远收不到数据 | 名字只有生成物/轴表一处定义，别手写第二份 |
| 8 | `Timer::Refresh` 早于 `Add` | timer 线程变成 512 字节 / HIGH | 先 `Add()`（§3.2） |
| 9 | CubeMX 重新生成 | 非 `USER CODE` 区被覆盖（栈 128、`configTOTAL_HEAP_SIZE` 15360 都会写回） | 我们改了哪些、就在哪复查 |
| 10 | 指令周期 vs 控制周期 | `CanManager.period_ms=10` 时 1kHz 控制环有效带宽只有 100Hz → 饱和极限环 | 已改 **3ms** |

---

## 10. 本工程当前拓扑

```
FreeRTOS 堆 48KB（configTOTAL_HEAP_SIZE）
├─ boot         8KB   HIGH(3)         app_main() → boot::Init() → CreateAll()，跑完长睡
├─ control      2KB   HIGH(3)  1ms    控制环：三角波 → PID → 发布 Nm 到 /motor1/cmd
├─ module       4KB   MEDIUM(2) 5ms    XRobotMain：MonitorAll 扇出 motor1 / can_manager
├─ can_manager  2KB   HIGH(3)  3ms    CanManager 自建：0x1FE 成帧发送 + bus-off 监控
├─ libxr timer  2KB   MEDIUM(2)       health 20ms / report 100ms / 终端 10ms
├─ defaultTask  512B  osPriorityNormal  CubeMX 占位（空 osDelay(1)），不参与
└─ idle         512B
```

数据通路：

```
control ──发布 float(Nm)──► /motor1/cmd ──► DJIMotor ──► CanManager ──3ms 成帧──► CAN1 ──► GM6020
   ▲                                                                                        │
   └── Queue 订阅 /motor1/fb ◄── DJIMotor 解算 ◄── CanManager 收帧(CAN 中断, 0x204+ID) ◄────┘
```

---

## 11. 取材索引（要复核就照这个查）

| 主题 | 文件:行 |
|---|---|
| Thread = xTaskCreate 封装 | `Middlewares/Third_Party/LibXR/system/freertos/thread.hpp:64-100` |
| 优先级 STEP / 5 档 | 同上 `:7`、`:22-30` |
| Timer 1ms 刷新 / 计数调度 | `src/system/timer.cpp:17-25`、`:43-76` |
| Timer API | `src/system/timer.hpp:66-160` |
| Semaphore / Mutex / ASync | `src/system/semaphore.hpp:37-101`、`mutex.hpp:38-82`、`async.hpp:44-138` |
| Topic 创建或查找 + 类型断言 | `src/middleware/message/topic.cpp:137-151`、`:197` |
| 发布分发（四种订阅者语义） | `src/middleware/message/publish.cpp:12-78` |
| Queue 订阅者（无条件入队） | `src/middleware/message/subscriber/queue.hpp:85-99` |
| Sync 订阅者 Wait 语义 | `src/middleware/message/subscriber/sync.hpp:151-186` |
| ApplicationManager / MonitorAll | `src/middleware/app_framework/application.hpp:22-88` |
| HardwareContainer | `src/middleware/app_framework/hardware.hpp:86-133` |
| 官方 README（XRobot = MonitorAll 主循环） | `xrobot-0.3.1.dist-info/METADATA:363`、`:386-389`、`:402-417` |
| 官方 README（app_main 放哪） | `libxr-5.2.4.dist-info/METADATA:576-582` |
| 官方生成器（User Code 3 默认内容） | `site-packages/libxr/GeneratorCodeSTM32.py`（`user_code_def_3`） |
| 官方生成器（主循环） | `site-packages/xrobot/GenerateMain.py:481-483` |
| 模块 = manifest + 构造 + OnMonitor + 自建线程 | `Modules/CanManager/CanManager.hpp:4-14`、`:269`、`:349`、`:380` |
| 本工程启动链偏离 | `Core/Src/freertos.c:105-132`、`User/boot.cpp`、`User/task/tasks.cpp` |

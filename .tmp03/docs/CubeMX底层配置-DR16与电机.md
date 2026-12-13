# CubeMX 底层配置：DR16（DBUS）+ 电机（CAN1）

> 目标：在 **RoboMaster 开发板 C 型** 上把 DR16 接收机的信号收进来、并把 CAN1 配好以便驱动电机。
> 这份只讲**底层硬件配置**，不含业务代码（业务代码见 `docs/DR16遥控云台说明.md`）。
> 依据：`RoboMaster 开发板 C 型用户手册.pdf` 第 10 页（UART 接口）、第 13 页（DBUS 接口）、
> 第 17–18 页《附单板网络名与 IO 对照表》。

---

## 0. ★★ 一句话结论（先看这个，能省一天）★★

**C 板的 DBUS 接在 `USART3_RX = PC11` 上，不是 USART6。**

手册第 13 页原文：

> 开发板集成 1 路 DBUS 接口，与 PWM 接口共用一个连接器，其接口原理图如下所示。
> **DBUS 信号经反相电路后连接到 STM32 的 UART3**，波特率一般设置为 **100kbps**。

而且**板载已经有反相电路**了：`Q10 (PMBT3904)` + `R109 (4.7k)` 的共射极反相器，
输出直接接到 `UART3_RX`。所以：

* ✅ **不需要自己加反相器**
* ✅ **不需要软件反相**（STM32F4 本来也没有 RXINV）
* ❌ 之前把 DR16 挂在 USART6 上是**错的** —— USART6 是给**裁判系统电源模块**用的 3-pin 口

而串口参数（**100000 / 8 数据位 / 偶校验 / 1 停止位**）里，"8 数据位 + 偶校验"
在 CubeMX 里要填成 **`Word Length = 9 Bits (including Parity)`** —— 详见 §3.3，
那里给了三条独立证据（含 LibXR 驱动源码里的原句）。

> ★ 还有一处极易看错的地方：手册接口图上写的是 **`DBUS (Pin-C8)`**，
> 那是 **24-pin 连接器上的第 C8 个位置**，**不是 MCU 的 PC8**。
> MCU 的 PC8 在手册附表里被 **5V 接口（TIM3_CH3）** 占着，
> DBUS 真正落在 **PC11** 上。详见 §2。

---

## 1. 板子身份确认

拿手册第 17–18 页的对照表和本工程 `INFANTRY01.ioc` 逐条对，完全一致，确认就是 C 板：

| 功能 | 网络名 | 手册给的 IO | `INFANTRY01.ioc` 现状 |
|---|---|---|---|
| UART 接口（4-pin） | UART1_TX / UART1_RX | **PA9 / PB7** | `PA9=USART1_TX`, `PB7=USART1_RX` ✅ |
| UART 接口（3-pin，裁判系统） | UART6_TX / UART6_RX | **PG14 / PG9** | `PG14=USART6_TX`, `PG9=USART6_RX` ✅ |
| CAN1 总线接口 | CAN1_TX / CAN1_RX | **PD1 / PD0** | `PD1=CAN1_TX`, `PD0=CAN1_RX` ✅ |
| CAN2 总线接口 | CAN2_TX / CAN2_RX | **PB6 / PB5** | `PB6=CAN2_TX`, `PB5=CAN2_RX` ✅ |
| **DBUS 接口** | **UART3_RX** | **PC11** | ❌ **还没配** |

> ⚠️ **丝印陷阱**（手册第 10 页原文）：
> 「开发板的外壳丝印（UART1 与 UART2）与 STM32 的实际串口配置并不对应，
> 外壳丝印 **UART1 对应 STM32 的 UART6**，外壳丝印 **UART2 对应 STM32 的 UART1**。」
> 插线别看丝印，看引脚。

---

## 2. 接线 —— ★★ 先分清 "Pin-C8" 和 "PC8" 是两样东西 ★★

手册里同时出现了 **Pin-C8** 和 **PC8**，它们**完全无关**：

| 写法 | 出现在哪 | 是什么 | 和 DBUS 的关系 |
|---|---|---|---|
| **Pin-C8** | 第 13 页接口图：`DBUS (Pin-C8)` | **24-pin 连接器（J16）上的机械位置** —— C 排第 8 个脚 | ✅ **就是它**，DBUS 信号在这 |
| **PC8** | 第 17 页附表：`5V 接口  TIM3_CH3  PC8` | **MCU 的 Port C Pin 8**，板上用来做 **5V 输出口的 PWM 调光** | ❌ 已经被 5V 接口占了，**不可能是 DBUS** |
| **PC11** | 第 18 页附表：`DBUS 接口  UART3_RX  PC11` | **MCU 的 Port C Pin 11** | ✅ DBUS 信号经过反相器后进这里 |

所以完整的关系是：

```
DR16 接收机 ──►  24-pin 连接器的 Pin-C8   ──►  板载反相器（Q10 + R109）──►  MCU 的 PC11 = USART3_RX
                （机械位置，手册接口图标 "Pin-C8"）                          （手册附表标 "PC11"）
```

**验证方法**：在 CubeMX 里看 `PC8` 引脚 —— 它不会空着，或者你去看手册附表那一行
`5V 接口 TIM3_CH3 PC8`，就明白 PC8 已经有主了。**要配的是 PC11。**

### 24-pin 连接器（J16）的线序

| 位置 | 信号 |
|---|---|
| **Pin-C8** | **DBUS 信号** ← 插这里 |
| Pin-C1 … C7 | PWM（TIM8_CH3=PI7 / TIM1_CH4=PE14 / TIM1_CH3=PE13 / TIM8_CH2=PI6 / TIM1_CH2=PE11 / TIM8_CH1=PC6 / TIM1_CH1=PE9） |
| Pin-B1 / B8 | 5V |
| Pin-A1 / A8 | GND |
| Pin-A7 / B7 | 空 |

* DR16 接收机的三根线（5V / GND / 信号）接到 **5V(B1 或 B8) + GND(A1 或 A8) + 信号(C8)**
* ★ 用了 C8 做 DBUS 之后，**C8 就不能再当 PWM 用了**
* ★ 3-pin 那个 UART 口（丝印 UART1、实际 **USART6**，PG9/PG14）是留给裁判系统电源模块的，**别插错**
* ★ 板载反相器已经在 DBUS→PC11 这一路上，**不要再串一个反相器**

### ★ Pin-B8 / Pin-A8 要不要在 CubeMX 里设？—— 不用，它们是纯电源

| 位置 | 信号 | 网络 | 谁控制 | CubeMX |
|---|---|---|---|---|
| Pin-B1 / **Pin-B8** | **5V** | `VCC_5V_M`（24V→5V 降压 @5A） | **无人控制，直出** | ❌ 没有可配的 |
| Pin-A1 / **Pin-A8** | **GND** | PGND | —— | ❌ |
| Pin-C8 | DBUS 信号 | → 反相器 → PC11 | —— | ✅ 配 USART3/PC11 |

**这两个脚在 MCU 侧没有任何对应引脚**，是硬连到 24V→5V 降压电路上的，
所以 CubeMX 里**既搜不到、也不需要配**。DR16 接收机直接从它们取电：

```
接收机 信号 → Pin-C8
接收机 5V   → Pin-B8（或 B1，同一个网络）
接收机 GND  → Pin-A8（或 A1，同一个网络）
```

### ★★ 但是有个真会踩的坑：只插 USB 时这排 5V 是没有电的 ★★

手册第 10 页脚注原文：

> USB 供电只供给电源网络 `VCC_5V`，**不支持由电源网络 `VCC_5V_M` 供电的板载外设，例如 PWM 外设接口**。

也就是说：`VCC_5V_M` 是**从 24V 输入（XT30）降压来的**，**只插 micro USB 调试时它是 0V**。
后果是 DR16 接收机**根本没通电**，一个字节都收不到 ——
而现象和"串口配错了"长得一模一样（断点永不命中），极易查错方向。

⇒ **调试 DBUS 时必须把 24V（XT30 电源）也接上**，不能只靠 USB。

### 顺带把三个"5V"彻底分清

手册里出现三个 5V，来源和归属都不同，之前 PC8 的疑问就是混在这一步：

| 名称 | 网络 | 谁控制 | 物理位置 |
|---|---|---|---|
| PWM / DBUS 排的 5V（Pin-B1/B8） | **`VCC_5V_M`**（24V→5V @5A） | **无**（直出） | 24-pin 连接器 J16 |
| **可控 5V 接口** | `VCC_5V` | ★ **PC8 / TIM3_CH3** | **J5（2-pin，53398-0271）** |
| USB 接口的 5V | `VCC_5V`（VBUS） | 无 | micro USB |

那个"PC8 控制的 5V 接口"是**完全另一个接口**，手册第 9 页原文：

> **5V 接口**：开发板集成一个**可控的** 5V 电源接口，用户可以外接 **RoboMaster 红点激光器**，
> 对应的**开关控制 IO 为 PC8**，用户也可以通过 PWM 控制来实现对红外激光器的亮度调节。

原理图上它是 **J5**，由 `Q4 (YJL3400A)` MOS 从 `VCC_5V` 开关输出，栅极接 `TIM3_CH3`。
所以附表那行 `5V 接口　TIM3_CH3　PC8` 说的是**激光器那个口**，
**和 DBUS / PWM 排一毛钱关系都没有**——PC8 确实被占了，但它本来就与 DBUS 无关。

---

## 3. CubeMX 第一步：USART3（DBUS 收帧）

用 CubeMX 打开 `INFANTRY01.ioc` 之后：

### 3.1 打开外设

左侧 `Connectivity` → **USART3** → `Mode` 选 **Asynchronous**

选完引脚图上 **PC11 会变绿 = USART3_RX**，同时 **PC10 会被自动标成 USART3_TX**
（板子上 PC10 没接出去，下面用 "Receive Only" 把它放掉）。

### 3.2 Parameter Settings（★ 这一张表照着填）

| 选项卡 | 项 | 值 | 说明 |
|---|---|---|---|
| Basic Parameters | Baud Rate | **100000** Bits/s | DBUS 固定 100k |
| | **Word Length** | **9 Bits (including Parity)** | ★★ 见下面的坑 |
| | **Parity** | **Even** | DBUS 是偶校验 |
| | Stop Bits | **1** | |
| | **Data Direction** | **Receive Only** | ★ 只收不发，顺带把 PC10 放掉 |
| | Over Sampling | 16 | 默认 |
| Advanced Features | Auto Baud Rate | Disable | |
| | Overrun | Disable | |
| | DMA on RX Error | **Enable** | 配合下面 DMA 用 |
| | Data Invert / TX-RX Pin Swap / RX Invert | 全 Disable | ★ 板载已反相，软件再反就错两遍 |

### 3.3 ★★ 最大的坑：Word Length 要选 9 Bits，不是 8 ★★

STM32 的 **`Word Length` 是"包含校验位"的总位数**，不是"数据位数"。
DBUS 要求 **8 个数据位 + 1 个偶校验位 = 9 位**，所以：

```
Word Length = 9 Bits (including Parity)
Parity      = Even
```

如果按"8 数据位"的直觉选了 `8 Bits`，实际只有 7 个数据位 —— **帧会全错，一个有效帧都解不出来**，
而且不报任何错，现象就是"遥控没反应"。这个坑几乎所有第一次配 DBUS 的人都会踩。

### 三条独立证据（都查过原文，不是猜的）

**证据 1（最硬）：LibXR 的 STM32 串口驱动自己就是这么映射的。**

`Middlewares/Third_Party/LibXR/driver/st/stm32_uart.cpp:297-318` 是团队的"板级驱动"层，
`SetConfig()` 里逐字写着：

```cpp
case UART::Parity::NO_PARITY:
  uart_handle_->Init.Parity     = UART_PARITY_NONE;
  uart_handle_->Init.WordLength = UART_WORDLENGTH_8B;
  break;
case UART::Parity::EVEN:
  uart_handle_->Init.Parity     = UART_PARITY_EVEN;
  uart_handle_->Init.WordLength = UART_WORDLENGTH_9B;   // ← 偶校验 ⇒ 9B
  break;
case UART::Parity::ODD:
  uart_handle_->Init.Parity     = UART_PARITY_ODD;
  uart_handle_->Init.WordLength = UART_WORDLENGTH_9B;   // ← 奇校验也 ⇒ 9B
  break;
```

**偶校验 ⇒ `UART_WORDLENGTH_9B`**，这是框架作者给的答案。
也就是说 `boot.cpp` 里那句 `SetConfig({100000, EVEN, 8, 1})` 运行期设出来的就是 **9B + EVEN**。

> 🔎 顺带一个反直觉的细节：`SetConfig` 的 `data_bits` 参数**根本没被读** ——
> 它只 switch 了 `parity` 和 `stop_bits`，字长完全由 parity 反推。
> 所以传进去的那个 `8` 是"给人看的注释"，真正说了算的是 `Parity::EVEN`。

**证据 2：模块的解码代码要求线上是完整的 8 位字节。**

`Modules/RemoteControl/Details/DT7/DT7.cpp:22-25` 是纯位运算解码：

```cpp
candidate.rc.ch[0] = (bytes[0] | (bytes[1] << 8)) & 0x07ff;
candidate.rc.ch[1] = ((bytes[1] >> 3) | (bytes[2] << 5)) & 0x07ff;
candidate.rc.ch[2] = ((bytes[2] >> 6) | (bytes[3] << 2) | (bytes[4] << 10)) & 0x07ff;
candidate.rc.ch[3] = ((bytes[4] >> 1) | (bytes[5] << 7)) & 0x07ff;
```

它用到了 `bytes[1]` 的 bit 7、`bytes[4]` 的 bit 10…也就是**每一个字节的 8 位全部用上了**。
如果字长配成 8B（= 7 数据位 + 校验位），最高位就没了，`& 0x07ff` 出来的通道值全错。
配合 README 第 51 行"前四个通道按原始范围 `[364, 1684]` 校验"，可以确定**数据位必须是 8**。

**证据 3：同一块板、同一个串口的现成工程。**

同队的 `2026_Balanced_Gimbal` 也是 C 板衍生板、DR16 也在 USART3（PC10/PC11），
它的 `.ioc` 里逐字写着：

```
USART3.BaudRate=100000
USART3.Parity=PARITY_EVEN
USART3.WordLength=WORDLENGTH_9B
```

### ⚠️ 顺带说清楚：模块本身**不配**串口参数

`Modules/RemoteControl/README.md:6-7` 明确写了：

> UART 波特率、校验位、停止位、**反相**以及 DMA/中断由**板级驱动预先配置**；
> 不同遥控器协议的串口参数可能不同，**本模块不修改这些参数**。

所以"从模块代码里找 Word Length"是找不到的 —— 它只拿一个 `LibXR::UART*` 然后读字节。
串口参数的责任在**两个地方**：CubeMX（我们下面要配的）和 LibXR 的 `STM32UART::SetConfig`。
上面证据 1 就是在后者里找到的。

> 📌 **如果以后换 ET08A**（`Modules/RemoteControl/Details/ET08A/ET08A.hpp`，25 字节 SBUS-like 帧）：
> SBUS 是 **100000 / 8E / 2 停止位**，与 DT7 的 8E**1** 只差停止位 ——
> 换模块时别忘了把 `Stop Bits` 从 1 改成 2。

### 3.4 NVIC Settings

勾上 **USART3 global interrupt** → **Enabled**。

优先级和本工程现有的一致即可（CAN1_RX0 / USART1 / USART6 现在都是 **Preemption 5 / Sub 0**），
USART3 也填 **5 / 0**。

> 优先级不能随便调高：FreeRTOS 的 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 约束了
> "哪些中断里可以调 FromISR API"。跟现有的一起放 5 最省事。

### 3.5 DMA Settings（★ 用 LibXR/XRobot 就必须配）

`DMA Settings` 选项卡 → `Add` → 选 **USART3_RX**：

| 项 | 值 |
|---|---|
| DMA Request | **USART3_RX** |
| Channel | **DMA1 Stream1 / Channel 4**（CubeMX 会自动选对） |
| Direction | Peripheral To Memory |
| Priority | Low（或 Medium） |
| **Mode** | **Circular** ★ |
| Increment Address | Peripheral ☐ / Memory ☑ |
| Data Width | Peripheral **Byte** / Memory **Byte** |

**为什么必须加**：LibXR 的 `STM32UART` 在构造时会
`ASSERT(uart_handle_->hdmarx != NULL)`（`stm32_uart.cpp:354`），
并且用 `HAL_UARTEx_ReceiveToIdle_DMA`（**DMA 环形 + 空闲中断**）来收帧。
没配 DMA → 启动时直接 fatal，不是"收不到"而是"起不来"。

> 如果你**不**用 XRobot 框架、自己写裸 HAL，那也可以不加 DMA，
> 用 `HAL_UART_Receive_IT` 一字节一中断。DBUS 帧 18 字节 @100k ≈ 1.8 ms 一帧，
> 每字节一次中断（约 5.5 kHz）扛得住，但 CPU 占用高、且要自己滑动找帧。
> **本项目用 XRobot，请务必配环形 DMA。**

---

## 4. CubeMX 第二步：CAN1（驱动电机）

### 4.1 打开外设

左侧 `Connectivity` → **CAN1** → 勾 **Master**（有的版本是 `Activated`）。
引脚应自动落到 **PD0 = CAN1_RX / PD1 = CAN1_TX**（本工程已经是）。

### 4.2 Bit Timings（1 Mbps）

APB1 = **42 MHz**，要 1 Mbps：

| 项 | 值 |
|---|---|
| Prescaler (for Time Quantum) | **3** |
| Time Quanta in Bit Segment 1 | **9 Times**（也可 10） |
| Time Quanta in Bit Segment 2 | **4 Times**（也可 3，与上面配对） |
| ReSynchronization Jump Width | 1 Time |
| **Automatic Bus-Off Management** | **Enable** |
| **Automatic Wake-Up Mode** | **Enable** |
| Receive Fifo Locked Mode | Disable |
| Transmit Fifo Priority | Disable |

**校验**：`42 MHz ÷ 3 ÷ (1 + 9 + 4) = 1.000 Mbps` ✅
（本工程 `.config.yaml` 里现在就是 Prescaler 3 / BS1 9TQ / BS2 4TQ）

> 采样点 = `(1+9)/(1+9+4) = 71.4%`。C620 / GM6020 都能吃；
> 想更靠标准（≈87.5%）就用 `BS1 = 10TQ, BS2 = 3TQ` → `(1+10)/14 = 78.6%`。
> 换之前先确认全车所有板子统一，否则同一根总线上采样点不一致会偶发错误帧。

### 4.3 NVIC Settings

勾 **CAN1 RX0 interrupts** → **Enabled**（优先级 5 / 0）。

### 4.4 要不要配 CAN2？

C 板上 CAN2（PB5/PB6，4-pin）是给**板间通信**的（比如云台板 ↔ 底盘板，或者和超电/其他板）。
现在只驱动电机 → **只需要 CAN1**。CAN2 保持现状或禁用都行。

---

## 5. 时钟检查

`Clock Configuration` 页确认：

| 项 | 值 |
|---|---|
| HSE | 8 MHz（板载晶振） |
| SYSCLK / HCLK | **168 MHz** |
| **APB1 Prescaler** | **/4 → 42 MHz** ★（CAN1、USART3 都在 APB1） |
| APB2 Prescaler | /2 → 84 MHz（USART1、USART6 在 APB2） |

APB1 变了 → CAN 波特率和 USART3 波特率都会跟着变，两个都要重算/复核。

---

## 6. 引脚冲突自检

CubeMX 里如果有引脚变红/报警，对着这张表看（C 板上这些脚已经有主了）：

| 引脚 | 已被占用 |
|---|---|
| PC6 / PI6 / PI7 / PE9 / PE11 / PE13 / PE14 | PWM 接口（TIM8_CH1 / TIM8_CH2 / TIM8_CH3 / TIM1_CH1~4） |
| **PC11** | ← 我们要用的 DBUS，C 板上**没有别的用途** ✅ |
| PC10 | USART3_TX，板子没接出去；`Receive Only` 会自动放掉 ✅ |
| PC7 / PC9 / PC4 / PC5 | DCMI_D1 / I2C3_SDA / BMI088 INT_Accel / INT_Gyro |
| PF6 | TIM10_CH1 → **BMI088 加热**（见下面的备注） |
| PD0 / PD1 / PB5 / PB6 | CAN1 / CAN2 |

> 📌 **备注（现在不用管，将来接 IMU 时会撞）**：本工程现在把 **TIM10** 当 HAL 时基
> （`.config.yaml` 里 `Timebase.Source: TIM10`），而 C 板上 **TIM10_CH1 = PF6 是 BMI088 的加热 PWM**。
> 时基只用 TIM10 的更新中断、不用输出脚，所以**现在没有电气冲突**；
> 但等你要用 PF6 给 IMU 加热时，必须把 HAL 时基换到别的定时器（例如 TIM11）。

---

## 7. 生成代码 + XRobot 的两条命令

### 7.1 CubeMX 里

`Project Manager` → `Code Generator`：
* ✅ `Copy only the necessary library files`
* ✅ **`Generate peripheral initialization as a pair of '.c/.h' files per peripheral`**
  （本工程就是这种结构：`Core/Src/usart.c` / `can.c` / `dma.c`）
* `Toolchain / IDE`：`CMake`（本工程用 CMake + Ninja）

点 **GENERATE CODE**。生成后应该看到：

* `Core/Src/usart.c` 里多出 `MX_USART3_UART_Init()`
* `Core/Src/dma.c` 里多出 `hdma_usart3_rx` 的配置
* `Core/Src/stm32f4xx_it.c` 里多出 `USART3_IRQHandler` 和 `DMA1_Stream1_IRQHandler`
* `Core/Src/main.c` 的初始化序列里多出 `MX_USART3_UART_Init();`

### 7.2 ★ 但 CubeMX 只是第一步 —— 还要跑 XRobot 的生成器

本工程**不是**直接读 `.ioc` 的：`.ioc` 先被解析成 `.config.yaml`，
再由 `.config.yaml` 生成 `User/app_main.cpp`（里面才有 `STM32UART usart3(...)` 和
登记进 `HardwareContainer` 的那一行）。所以 CubeMX 生成完，**必须**再跑：

```powershell
# 在仓库根目录（INFANTRY01\）
xr_cubemx_cfg -d . --xrobot
```

这一条内部做两件事：`xr_parse_ioc -d . -o .config.yaml` → `xr_gen_code_stm32 -i .config.yaml -o User/app_main.cpp --xrobot`。

> ⚠️ `xr_cubemx_cfg` 还会尝试联网拉取锁定版本的 LibXR（`--git-source`）。
> 如果它卡住或报 git/ssh 错，就拆成两步手动跑（效果一样）：
>
> ```powershell
> xr_parse_ioc -d . -o .config.yaml
> xr_gen_code_stm32 -i .config.yaml -o User/app_main.cpp --xrobot
> ```

### 7.3 生成之后必须核对的三件事

1. **`User/app_main.cpp` 的 `USER CODE` 区还在**：
   `/* User Code Begin 3 */` 里的 `boot::Init(peripherals);` 必须原样保留
   （生成器是按标记保留的，正常不会丢，但**每次生成后都瞄一眼**）。
2. **`HardwareContainer` 里出现了 usart3**，类似：
   ```cpp
   STM32UART usart3(&huart3, usart3_rx_buf, usart3_tx_buf, 5);
   ...
   LibXR::Entry<LibXR::UART>({usart3, {"usart3"}}),
   ```
3. **`User/libxr_config.yaml` 会被重写**（生成器的标准行为）：
   里面**注释会全部丢掉**，而且 USART3 的 buffer/queue 大小会被填成默认值。
   需要在生成后再补一段（与 usart1/usart6 对齐）：
   ```yaml
   USART:
     usart3:
       tx_buffer_size: 512
       rx_buffer_size: 512
       dma_section: ''
       tx_queue_size: 5
   ```

---

## 8. 底层怎么验证（★ 一行业务代码都不用写）

烧进去之后，用调试器（DAPLink + 这里已有的 `daplink.cfg`）验证"字节到底进没进来"：

**方案 A：断点（最快）**

在 `HAL_UARTEx_RxEventCallback`（`Middlewares/Third_Party/LibXR/driver/st/stm32_uart.cpp:457`）
或 `STM32_UART_RX_ISR_Handler` 下断点，全速跑。

* **每 ~1.8 ms 命中一次**（遥控器开着）→ ✅ 硬件链路通了
* **永远不命中** → 接线 / 波特率 / 校验位三选一，按 §3.3 的 Word Length 先查

> 为什么不用写代码就能命中：LibXR 的 `STM32UART` 构造函数里就
> `SetRxDMA()` → `HAL_UARTEx_ReceiveToIdle_DMA(...)`，DMA 从一上电就在收，
> 空闲中断回调是 LibXR 自己定义的（`stm32_uart.cpp:457`）。所以底层通了就一定有中断。

**方案 B：看内存**

`usart3_rx_buf`（`User/app_main.cpp` 里的 `static uint8_t usart3_rx_buf[512]`）
在 watch 窗口里看。遥控器开着时内容应该**一直在变**；
DBUS 帧 18 字节、无帧头无 CRC，所以看不到规整的同步字，**"在变"就是对的**。

**方案 C：反证**

把遥控器关掉 → 断点立刻不再命中；打开 → 又开始命中。
这一对现象能排除"PC11 上的噪声被误当成帧"。

### 底层通了之后，代码这边还要改的地方

（现在**不用动**，等你确认底层 OK 再一起做。列在这里是为了让你知道 CubeMX 的选择会影响哪里。）

| 位置 | 要改成 |
|---|---|
| `User/xrobot.yaml` 的 `RC_DT7.sbus_alias` | `"usart6"` → **`"usart3"`** |
| `User/boot.cpp` 第 ⑤b 步 | 现在是 `FindOrExit<LibXR::UART>({"usart6"})->SetConfig({100000, EVEN, 8, 1})`。**CubeMX 里已经配成 100000 8E1 之后，这一步就可以整段删掉** |
| `User/libxr_config.yaml` | 加 USART3 段（见 §7.3）+ `device_aliases` 里给 usart3 挂 `sbus_uart` 别名（可选） |
| `User/xrobot_main.hpp` | 跑 `xrobot_gen_main` 重新生成 |
| 编译 | 重跑一次 CMake configure（`User/app_main.cpp` 变了） |

---

## 9. 一次性检查清单（照着打勾）

- [ ] CubeMX 打开 `INFANTRY01.ioc`
- [ ] USART3 → Asynchronous → 引脚落在 **PC11**
- [ ] USART3 参数：**100000 / 9 Bits(including Parity) / Even / 1** / **Receive Only**
- [ ] USART3 高级项：Auto Baud 关、**RX Invert 关**（板载已反相）
- [ ] USART3 **NVIC 全局中断 = Enabled（5/0）**
- [ ] USART3 **DMA：USART3_RX = DMA1 Stream1 Ch4，Circular，Byte/Byte**
- [ ] CAN1 → Master；Prescaler **3**、BS1 **9TQ**、BS2 **4TQ** → 1 Mbps
- [ ] CAN1 **NVIC RX0 = Enabled（5/0）**
- [ ] 时钟：HCLK 168 MHz、**APB1 = 42 MHz**
- [ ] 没有引脚冲突（PC11 空闲 ✅）
- [ ] 代码生成器勾上 "pair of .c/.h files per peripheral"
- [ ] **GENERATE CODE**
- [ ] `xr_cubemx_cfg -d . --xrobot`（或拆成 `xr_parse_ioc` + `xr_gen_code_stm32` 两步）
- [ ] 核对 `User/app_main.cpp` 的 `boot::Init(peripherals);` 还在
- [ ] `User/libxr_config.yaml` 补上 usart3 的 buffer/queue
- [ ] 编译、烧录
- [ ] 断点验证 `HAL_UARTEx_RxEventCallback` 每 ~1.8 ms 命中
- [ ] **接上 24V（XT30）** —— 只插 USB 的话 Pin-B8 的 5V 没有电，接收机不工作
- [ ] 接线：接收机 5V/GND/**信号 → 24-pin 连接器的 Pin-B8 / Pin-A8 / Pin-C8**（不是 MCU 的 PC8！PC8 是激光器那个可控 5V 口）
- [ ] Pin-B8 对 Pin-A8 量一下 = 5V（这一步能一次排掉"接收机没供电"）

---

## 10. 常见坑速查

| 现象 | 原因 |
|---|---|
| 一个字节都收不到 | **Word Length 选了 8 Bits**（应该 9 Bits + Even）← 最高频 |
| 一个字节都收不到 | 线插在了 **PC8** —— 那是 MCU 的 5V 接口脚，不是 DBUS。DBUS 在 **Pin-C8**（连接器位置）→ **PC11**（MCU 脚） |
| 一个字节都收不到（串口配得没问题） | ★ **只插了 micro USB，没接 24V** → `VCC_5V_M` 没电 → 接收机根本没通电。接上 XT30 24V |
| 断点永不命中、怎么查都对不上 | 同上；先用万用表量 **Pin-B8 对 Pin-A8** 是不是 5V |
| 一个字节都收不到 | 线插在了 3-pin UART（丝印 UART1 / 实际 USART6），那是裁判系统的口 |
| 一个字节都收不到 | `Data Direction` 选成了 `Disable` 或没开 USART3 全局中断 |
| 启动就 fatal / `ASSERT` 挂住 | DMA 没配 → LibXR `STM32UART` 的 `ASSERT(hdmarx != NULL)` 触发 |
| 收得到但全是垃圾 | 波特率不是 100000；或者 `RX Invert` 被勾上了（板载已反相，等于反了两次） |
| 收得到但解不出帧 | 校验位/字长错（同第 1 条）；或信号线接触不良（DBUS 无 CRC，靠字段范围校验，坏一字节就丢一帧） |
| CubeMX 里 PC10 一直红/被占 | 把 `Data Direction` 改成 `Receive Only` 就会放掉 PC10 |
| 重新生成后 `boot::Init` 没了 | `USER CODE` 标记被破坏过 —— 去 `User/app_main.cpp` 的 `/* User Code Begin 3 */` 区补回来 |

# RemoteControl

基于 LibXR UART 的批量接收与线程解码模块，使用 `RemoteControl<T>` 实例化。

构造函数直接接收 `LibXR::UART& sbus_uart`，该串口只能由本模块读取。
值参数默认值为 `topic_name="/remote"`、`thread_stack=1024`、`priority=MEDIUM`。
旧 `sbus_alias` 改为对象依赖 `sbus_uart`，旧配置 `stack_size` 对应 `thread_stack`。
UART 波特率、校验位、停止位、反相以及 DMA/中断由板级驱动预先配置；
不同遥控器协议的串口参数可能不同，本模块不修改这些参数。
底层 UART RX 队列容量必须至少为 `T::FrameSize`，并应留足解码期间接收数据的空间。

接收流程：

- 构造时启动首次读取，此后由 `OnRead` 完成回调持续重新挂接，与解码耗时无关。
  无积压时先等一个字节，已有数据时每批最多搬运一帧，避免残帧等待额外一整帧。
- 完成回调将数据 `PushBatch` 到四帧容量的 SPSC 队列，通过
  `PostFromCallback(in_isr)` 唤醒线程；回调不执行解码。
  重新挂接保留 `in_isr` 上下文，使用原子状态交接压平同步完成的递归回调。
- 队列长度 `>= T::FrameSize` 时，线程调用 `SBUSToRC(queue)`，直到不足一帧。
  保留残帧。线程只等待和解码，不负责提交读取。
- 队列满时丢弃新批次，`DroppedByteCount()` 返回累计丢弃字节数，接收链继续挂接。
  不从回调弹出或重置队列，保持单生产者/单消费者语义。
- 读取失败时终止当前回调链，由下一次 `OnMonitor()` 重试，避免 ISR 无限重试。
  需要应用定期调用 `MonitorAll()`；解码线程不参与恢复。

`T` 必须可默认构造，并满足 `Module::Remote::Remote`：定义正数的
`static constexpr std::size_t FrameSize`、`ProcessedType`、
`SBUSToRC(LibXR::SPSCQueue<std::byte>&)` 和 `GetProcessedData()`。
两个方法的返回类型均须与 `ProcessedType` 完全一致。
`SBUSToRC` 负责帧校验和失步恢复：每次调用必须消费一帧或丢弃失步字节，
否则解码线程会空转。接收与解码并行，不能通过调用前后的队列长度判断消费进度。

其他线程可调用模块的 `GetProcessedData()` 获取加锁后的结果副本，不可从 ISR 调用。
线程栈大小和优先级由构造函数传入。模块、硬件及应用管理器需保持整个运行期存活；
当前没有停止线程或注销回调的接口。

DT7 已适配，可按以下方式实例化（对象需要保持整个运行期存活）：

```cpp
#include "Details/DT7/DT7.hpp"
#include "RemoteControl.hpp"

static RemoteControl<Module::Remote::DT7::Remote> remote(
    uart5,
    "/remote",
    1024,
    LibXR::Thread::Priority::MEDIUM);
auto data = remote.GetProcessedData();
```

DT7 解码 18 字节 DBUS 帧，保留 `rc.ch[5]`、`rc.s[2]`、`mouse` 和 `key.v` 字段。
前四个实际摇杆通道按原始范围 `[364, 1684]` 校验，减去中点 1024 后输出 `[-660, 660]`，
绝对值小于 5 时归零。`rc.s[0]` 对应第 5 字节的位 4–5，`rc.s[1]` 对应位 6–7；
开关值必须为 1/2/3，鼠标按钮必须为 0/1，鼠标三轴按小端有符号 16 位数解码。

`rc.ch[4]` 继续保存原实现从第 16、17 保留字节解出的兼容值，不参与范围校验。
不足 18 字节时不消费数据；有效候选消费 18 字节，无效候选只消费 1 字节，
由工作线程继续滑动检查。DBUS 无帧头和 CRC，字段校验只是失步恢复的启发式判断，
不能排除错位数据恰好通过校验。无效帧不覆盖上次有效结果；初始结果全零，
尚未实现掉线计时或失联归零，`GetProcessedData()` 本身不表示遥控器在线。

ET08A 也已适配，可将模板参数替换为 `Module::Remote::ET08A::Remote`。
它使用 25 字节 SBUS-like 帧：第 0 字节必须为 `0x0f`，第 24 字节必须为 `0x00`，
第 23 字节为连接状态；`0x03` 表示已连接，`0x07` 表示已连接但有警告。

ET08A 的 `ProcessedType` 包含：

- `rc.ch[4]`：4 个通道的有符号值，原始值减去中点 `1024`；
- `rc.s[4]`：4 个三档开关，原始值 `353`、`1024` 分别映射为 `UP`、`MID`，其余值映射为 `DOWN`；
- `rc_temp.ch[4]` 和 `rc_temp.s[4]`：未做中心值转换的原始解码值。

帧不完整时不消费数据；帧头或帧尾错误时只丢弃一个字节并继续滑动重同步。
连接状态无效的完整帧会被消费，但不会覆盖上一次有效结果。当前实现不额外维护在线计时。

例如：

```cpp
#include "RemoteControl.hpp"

static RemoteControl<Module::Remote::ET08A::Remote> remote(
    uart5,
    "/remote",
    1024,
    LibXR::Thread::Priority::MEDIUM);
```

Linux 主机测试使用实际 LibXR ReadPort、队列、信号量及线程，以伪 UART 输入验证接收链，
并同时运行 DT7 和 ET08A 解码测试：

```sh
cmake -S src/targets/h723-demo/xr/Modules/scu-hotpot/RemoteControl/tests -B build/remote-control-tests \
  -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Debug
cmake --build build/remote-control-tests -j4
ctest --test-dir build/remote-control-tests --output-on-failure
```

macOS 主机没有 LibXR 的 Linux 线程后端，配置时会使用 `None` 后端；只配置不依赖线程
的 DT7/ET08A 解码测试；接收线程测试必须在 Linux 执行，不能计为 macOS 已通过：

```sh
cmake -S src/targets/h723-demo/xr/Modules/scu-hotpot/RemoteControl/tests -B build/remote-control-host-tests \
  -DCMAKE_BUILD_TYPE=Debug
cmake --build build/remote-control-host-tests --target et08a_tests
ctest --test-dir build/remote-control-host-tests \
  --output-on-failure -R '^ET08ADecode\.'
```

DT7 的 XRobot 1.0 配置：

```yaml
modules:
  - module: scu-hotpot/RemoteControl
    id: rc_dt7
    template_args:
      - Module::Remote::DT7::Remote
    args:
      - sbus_uart: uart5
      - topic_name: "/remote"
      - thread_stack: 1024
      - priority: LibXR::Thread::Priority::MEDIUM
```

独立测试仓库可用 `-DLIBXR_SOURCE_DIR=<LibXR源码目录>` 指定依赖；默认相对于本工作区发现 LibXR。

## 共享原始帧 codec

`Details/Wire.hpp` 定义正常对齐的 DT7/ET08A 原始帧及外部 codec，使用共享 Lsb0
11 位通道操作。DT7 的鼠标/键盘/保留轮值使用固定数值 codec，ET08A 保留完整
16 通道原始数据；业务映射继续只使用原有通道。原始 codec 不判断连接状态或
重新同步，Peek/Pop、滑动消费、死区、开关和失联规则继续由 Remote 负责。
构建显式链接 `LibHT::serialization`。macOS 可运行 decoder/codec 测试；现有
Linux 线程收发测试仍是独立入口，未在其他平台上计为通过。

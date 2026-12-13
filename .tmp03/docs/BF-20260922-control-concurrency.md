# BF-20260922：云台 PID 反馈与跨线程同步

## 问题

- POS 单环 PD 的注释要求 D 项使用低通速度，实际调用却由原始位置差分计算 D 项。
- 终端线程与控制/health 线程通过 `volatile` 变量交换状态和组合请求，缺少 C++ happens-before，位置请求也不是一个不可分割消息。
- boot 将 DR16 串口参数设置到 `usart6`，而 `sbus_uart` 实际映射到 `usart3`。

## 根因

- 调用了 `PID::Calculate(sp, fb, dt)`，而不是带外部反馈导数的重载。
- 把 `volatile` 误当成线程同步；它不提供原子性、内存顺序或消息边界。
- 启动层使用了过期的 UART 名称，没有按硬件容器别名查找实际遥控串口。

## 修改

- `User/driver/axis.cpp`：POS direct 使用 `vel_fb_` 作为外部反馈导数。
- `User/task/tasks.cpp`：独立状态改用 `std::atomic`；`SEED/ZERO/POS_DELTA` 改用 LibXR `SPSCQueue` 传递完整请求；终端线程不再直接调用 `Axis::Disable()`。
- `User/task/task_loop.hpp`：跨线程统计值改用 relaxed atomic。
- `User/boot.cpp`、`User/boot.hpp`、`User/driver/rc.hpp`：运行期通过原有 `sbus_uart` 别名配置实际 USART3，并修正文档性注释。
- 未修改 `Modules/` 内容；保留现有 `sbus_alias`、`sbus_uart` 和解码接口命名。

## 验证

- ARM GCC 14.3.1 `-fsyntax-only`：`axis.cpp`、`tasks.cpp`、`boot.cpp` 通过。
- 全量 CMake configure 未通过：工程工具链文件预设 `CMAKE_CXX_COMPILER_ID`，导致 CMake 无法识别 C++ compile features；该错误发生于本次源码编译之前。
- 上板动态验证：未执行。

## 剩余风险

- `set` 命令仍会从终端线程更新 PID 参数与 Axis；它不是本次 `volatile` 替换的一部分，后续应迁入同一控制请求队列。
- `rc`/`axis` 等诊断命令读取控制线程快照，仍需统一只读快照发布机制才能在 C++ 内存模型下完全消除诊断路径 data race。
- PID 数值仍是安全起调值；最终参数需要装车后的阶跃/扫频数据验证。

## 状态

- Review：self-checked、tool-verified syntax；无外部评审记录。
- Git snapshot：未创建（用户未要求 commit/tag）。
- 回滚：撤销上述 `User/` 文件对应修改并删除本记录；不要改动 `Modules/`。

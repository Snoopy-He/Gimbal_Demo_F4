# BF-20260922：LibXR 与 RemoteControl 协同升级

## 问题

新版 `RemoteControl` 使用 `LibXR::ReadPort::Capacity()` 检查接收队列容量；工程原先固定在
LibXR `c512b364ab1f0646bb86c4929ac5877e1bc7b62d`，该版本没有此公开接口，不能单独替换模块。

## 根因

模块快照与工程内 LibXR 版本不匹配。旧模块通过 `queue_data_->MaxSize()` 访问 `ReadPort`
内部状态；新模块面向 LibXR `4e9670164541b6af6b600a6d544115a9b3e49d98` 的公开 API。

## 修改

- `Middlewares/Third_Party/LibXR`：切换到提交
  `4e9670164541b6af6b600a6d544115a9b3e49d98`。
- `Middlewares/Third_Party/LibXR/lib/Eigen/CMakeLists.txt`：保留原工程已有的 CMP0146
  兼容补丁。
- `Modules/RemoteControl/RemoteControl.hpp`：改用 `ReadPort::Capacity()`。
- `Modules/RemoteControl/tests/`：加入 DT7、ET08A、UART 分片、失步恢复、队列溢出和
  并发到达测试。

## 验证

- `cmake --build build/Debug --parallel 8`：通过，生成 `build/Debug/INFANTRY01.elf`。
- 链接后占用：FLASH 119336 B，RAM 59112 B。
- 主机单元测试：未执行。本机缺少宿主 C/C++ 编译器，CMake 在 `project()` 阶段停止；
  这不是测试用例失败。
- 真机烧录与动态遥控测试：用户确认正常运行（2026-09-22）。

## 剩余风险

- LibXR 是跨 540 个文件的大版本升级；本工程使用到的烧录、启动、遥控与云台控制链已由
  用户完成真机验证，未覆盖的 LibXR 外设与平台仍不据此视为已验证。
- RemoteControl 主机测试需在安装 GTest 和宿主编译器的 Linux/macOS 环境运行。

## 审查与快照

- 审查状态：自审通过，非多人签名。
- Git 快照：未创建（未提交、未打标签）。
- 回滚点：LibXR 原提交
  `c512b364ab1f0646bb86c4929ac5877e1bc7b62d`；RemoteControl 的旧容量检查可由 Git
  恢复，测试目录可按本次变更清单移除。

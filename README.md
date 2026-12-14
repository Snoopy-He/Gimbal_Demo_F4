# Gimbal Demo F4

STM32F407 云台工程，使用 STM32 HAL、FreeRTOS、LibXR 和 XRobot 模块。

## 获取完整源码

```powershell
git clone --recurse-submodules https://github.com/Snoopy-He/Gimbal_Demo_F4.git
cd Gimbal_Demo_F4
```

已有仓库更新后执行：

```powershell
git pull --ff-only
git submodule update --init --recursive
```

`Middlewares/Third_Party/LibXR` 是固定版本的公开子模块，必须初始化。六个
`Modules/scu-hotpot/` 模块以源码快照随本仓库提供，包括本工程对 BMI088
头文件引用的修改；来源版本记录在 `xrobot.lock`。编译无需访问阿里云模块仓库。
`Modules/CMakeLists.txt` 和 `User/xrobot_main.hpp` 也随仓库提供。

### 在两台电脑上核对 Git 版本

在各自的仓库根目录执行以下只读命令。

```powershell
git rev-parse HEAD
git submodule status --recursive
git status --short --ignore-submodules=none
```

先比较两台电脑的主仓库提交号。提交号相同时，再看子模块状态行的首字符。
空格表示版本与主仓库记录一致，减号表示尚未初始化，加号表示检出的版本不同，
字母 U 表示合并冲突。最后一条命令用于检查本地改动，也会列出未跟踪且未被忽略的文件。

## 构建

安装 CMake（3.22 或更新版本）、Ninja 和支持 C++23 的 Arm GNU Toolchain，
并将 `cmake`、`ninja`、`arm-none-eabi-gcc`、`arm-none-eabi-g++` 加入 PATH。
本工程验证工具链为 STM32Cube 的 GNU Tools for STM32 15.3.1+st.1。
这些工具需要在新电脑上安装，不能用另一台电脑的 `build/` 缓存替代。

在仓库根目录执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug -j 8
```

产物位于 `build/Debug/Gimbal_Demo.elf`、`.hex`、`.bin`。
首次完整检出后的构建不需要安装 XRobot CLI，也不需要重新生成 CubeMX 代码。

已有工作目录报 `xrobot_main.hpp is stale`，或修改了 YAML、模块接口、硬件注册后，
在仓库根目录用项目的生成脚本读取随仓库提供的模块源码，再构建：

```powershell
python tools/generate_xrobot.py
cmake --preset Debug
cmake --build --preset Debug -j 8
```

脚本使用 XRobot 1.0.1 的生成器并将参与摘要计算的文本输入统一为 LF，保留本地内容修改。
支持当前 Python 环境或 pipx 安装的 XRobot。缺少生成器时，用 Python 3.10 或更新版本执行
`python -m pip install xrobot==1.0.1`。原生 `xrobot gen` 和 `xrobot setup` 要求模块为独立的 Git 检出。
本仓库以普通文件跟踪模块，请保留这些目录并使用上述脚本。

VS Code 配置使用 STM32Cube 扩展的 `cube-cmake` 命令；未安装该扩展时，
可直接在终端使用上述标准 CMake 命令构建。

发射任务目前只有空入口，尚未启动或接入发射控制流程；构建成功不表示该功能已完成。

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

如果修改 `User/xrobot.yaml`、模块接口或硬件注册，安装 XRobot CLI
（本工程生成工具版本为 1.0.1），再执行并提交生成文件：

```powershell
xrobot gen -c User/xrobot.yaml
cmake --preset Debug
cmake --build --preset Debug -j 8
```

不要为日常构建运行 `xrobot setup`：它会访问 `xrobot.lock` 中的模块来源，
可能需要阿里云 SSH 权限并替换工程携带的模块快照。
`.gitattributes` 固定 XRobot 输入的 LF 换行，避免跨电脑检出后摘要校验失败。

VS Code 配置使用 STM32Cube 扩展的 `cube-cmake` 命令；未安装该扩展时，
可直接在终端使用上述标准 CMake 命令构建。

发射任务目前只有空入口，尚未启动或接入发射控制流程；构建成功不表示该功能已完成。

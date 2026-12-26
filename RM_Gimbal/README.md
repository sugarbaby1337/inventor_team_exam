# RM_Gimbal · STM32F103C8T6 二轴视觉跟踪云台

本目录是团队电控的学习与联调参考实现。STM32 使用 C 和 STM32CubeF1 HAL，在裸机主循环中处理手动控制、视觉跟踪、丢失回中、电压告警与 MPU6500 采样。视觉接口对接同仓库的 [RM_Vision_CPP](../RM_Vision_CPP/README.md)，采用 ArmorLink v1 的 **35 字节 AIM 帧**，115200 8N1。

**默认关闭全部 PWM，尚未上板。** 学习板只做串口模拟。成品板的舵机型号、方向、零点、端点脉宽、分压和底板接线待实测。日志中 `md` 是角度指令，1000 md = 1°。`out=0` 时即使角度变化也不会输出 PWM。

## 第一次运行

在仓库根目录打开 PowerShell。先装 Python 3.9 或以上版本及支持 C11 的 GCC 或 Clang。下列命令只在电脑上运行，无需开发板、串口、树莓派或 OpenCV。

```powershell
Set-Location .\RM_Gimbal
python build.py host
python tools/vision.py --mode duplicate
```

第一条构建命令会编译并运行 [控制测试](tests/test.c)、[视觉组协议测试](tests/test_link.c) 和 18 组 Python 发包回放。看见 `All C tests passed.`、`all golden-vector and parser checks passed` 和 `PASS Python encoder` 表示三项都通过。

第二条命令模拟右下方的目标。第一秒正常发帧，之后重复最后一帧。观察 CSV 中 `seq` 停在 30，`old` 持续增加，`state` 从 `TRACK` 进入 `RETURN` 再到 `WAIT`，最后两轴指令都为 0。换成 `--mode invalid` 可观察显式丢失时的 `HOLD` 阶段。

## 构建与测试

以下命令均在 `RM_Gimbal` 目录执行。脚本只把生成文件放在已忽略的 `build/` 下。请先检查本次命令是否成功，避免误用旧产物。

| 命令 | 用途 |
|---|---|
| `python build.py host` | 编译电脑端 C 测试程序并运行离线测试 |
| `python build.py learning` | 构建 KeysKing 版，生成 `build/learning_armorlink.hex` |
| `python build.py product` | 为 1.2 主控板构建固件，生成 `build/product_armorlink.hex` |
| `python build.py all` | 顺序执行上面三项，不烧录 |
| `python -B tests/check_profiles.py` | 在临时副本验证 8 组配置，只检查语法和预期报错 |
| `python -B tests/interop.py` | 重建主机测试，编译相邻视觉工程的 `src/protocol.cpp`，验证双向协议 |

- **主机编译器**优先使用 `HOST_CC`，否则搜索 PATH 中的 `gcc`、`cc`、`clang`。Windows 还会尝试系统安装记录中的 Dev-C++ MinGW。脚本用一小段 C 代码检查编译器是否可用。
- **固件编译器**需要 Arm GNU Toolchain，含 `arm-none-eabi-gcc`、`size`、`objcopy`、newlib-nano 和 nosys。优先查 `ARM_BIN`，再查 PATH，最后尝试 Windows 安装记录中的 STM32CubeIDE。可复用 CubeIDE 自带工具链。本工程使用独立 [构建脚本](build.py)、[链接脚本](board/f103c8.ld) 和随附的启动文件，没有 `.ioc` 或 CubeIDE 托管工程文件。`.elf` 用于调试，`.map` 用于查看内存分配，同时生成 `.hex` 和 `.bin`。
- **可选的 C++ 互测**需要 C++17。Windows 可用 MSVC x64 开发者终端，普通终端会尝试查找 Visual Studio 和 Windows SDK。也可通过 `HOST_CXX` 指定 `g++` 或 `clang++`。视觉工程在其他位置时，用 `python -B tests/interop.py "<视觉工程目录>"`。互测输出 `build/cpp_packets.txt` 和 `build/cpp_replay.csv`。
- **定位工具链**时，`HOST_CC` 和 `HOST_CXX` 填可执行文件完整路径，`ARM_BIN` 填包含交叉编译器的目录。可在当前 PowerShell 会话中设置，例如 `$env:HOST_CC = (Get-Command gcc).Source`。这些选项无需写到仓库里。

Python 用来调用编译器、生成数据和检查回放。烧入 STM32 的程序由 C 和启动汇编编译而成。离线回放仅依赖 Python 标准库，实际用 Python 打开串口时才需要 `pyserial`。Windows 也可用 [PowerShell 发包工具](tools/send.ps1)。

## 选对板子

| 版本 | 上电行为与接口 |
|---|---|
| `learning` | 先核对板载 CH343P 是否接 PA2/PA3。USART2 接收模拟帧并回传文本，约 1.5 s 后进入自动等待。保留 RGB 引脚，不启用成品板按键、电压采样和 I²C |
| `product` | USART2 对接视觉，USART1 用于日志和手动指令，SWD 独立。自检 600 ms，零位阶段 900 ms，随后进入手动模式。TIM3 预留两轴和独立测波的第三路，默认全部锁定 |

首次接板请先读 [IO、供电与标定](docs/接线与标定.md) 和 [学习板下载、串口与树莓派联调](docs/视觉协议.md)。离线测试结果、测量方法和待填记录见 [测试与验收](docs/测试与验收.md)。

## 从一帧数据读懂控制流程

1. [串口中断](board/serial.c) 把字节和到达时间写入环形队列。[主循环](board/main.c) 分批取出，避免连续串口数据挤占控制时间。
2. [协议解析](core/protocol.c) 检查长度、CRC、负载和序号，把归一化偏差还原为 640×480 基准下的像素差。ACK 只更新命令状态。
3. [控制器](core/gimbal.c) 的 `vision()` 只对新有效帧计算一次修正，`step()` 逐节拍限速。距最后有效目标达到 150 ms 时开始回中。重复帧、倒序帧和空帧都无法推迟回中。
4. [传感器](board/sensors.c) 提供电压和 IMU 状态。只有输出条件全部满足时，[定时器](board/hardware.c) 才会把角度指令转为 PWM。IMU 目前只读原始值。
5. [引脚和输出开关](board/pins.h)、[时间与分压参数](core/config.h)、[两轴标定表](core/gimbal.c) 集中管理板级假设。修改时同步复核测试预期。

## 来源与验证范围

电控参考实现由 AI（OpenAI Codex）辅助编写，供团队学习、审查和实测。当前证据仅覆盖主机仿真、协议互测和固件构建。机械精度、实际回中时间、负载能力、供电和视觉识别率仍待整机验证。

- [接口说明](docs/ArmorLink-v1.md) 依据 [视觉组协议](../RM_Vision_CPP/docs/PROTOCOL.md) 整理。`core/rm_vision_link.h` 和 `tests/test_link.c` 来自视觉组的 [firmware 目录](../RM_Vision_CPP/firmware/)，保留副本以便单独运行电控测试。
- `vendor/` 包含工程使用的 STM32CubeF1 V1.8.7 源码与许可文件。参见 [HAL](vendor/HAL/LICENSE.txt)、[CMSIS](vendor/CMSIS/LICENSE.txt)、[Device](vendor/device/LICENSE.txt) 和 [包许可](vendor/Package_license.md)。

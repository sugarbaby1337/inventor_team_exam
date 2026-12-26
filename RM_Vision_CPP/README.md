# RM Vision C++17：树莓派装甲板识别、跟踪与 UART 遥测

这是同一视觉方案的 C++17 实现，接口语义与 Python 版对齐：只识别当前选中的一种
颜色，对红/蓝装甲板灯条做几何配对和轻量滤波跟踪，并按 **ArmorLink v1** 通过 UART
向电控发送 AIM。协议字段与电控安全规则见 [协议文档](docs/PROTOCOL.md)，电控
C99 参考头文件仍是 [`firmware/rm_vision_link.h`](firmware/rm_vision_link.h)。

本文件夹是整理出的 **C++ 版独立源码包**（C++ 版单独放在 `RM_Vision_CPP` 文件夹），
根目录就是 CMake 工程；已包含源码、测试、配置、文档、固件协议参考与合成演示视频，
不含 OpenCV 构建目录、缓存或临时文件。原 Python 版单独放在 `RM_Vision_Python`。

> 实机状态：C++ 版在 Windows 开发机用 Zig/Clang 编译 OpenCV 4.12 后通过 65 个测试
> 用例、2763 个断言和红/蓝合成轨迹 benchmark；并已在真实 Raspberry Pi 4B + OV5647
> 上完成标定、实时采集、亮度阈值识别与 run.sh 生命周期实测。真实装甲板识别率、闭环
> 误差和长时间稳定性仍必须按 [实机调参与验收](docs/TUNING.md) 自行测量；合成数字
> 不能当作 95% 命中率或闭环误差的证明。优化前后的对照见 [性能优化记录](docs/OPTIMIZATION.md)。

![C++ 合成场景跟踪预览](docs/images/preview_tracking.png)

## 1. 与 Python 版的对应关系

| 能力 | Python 版 | C++17 版 |
|---|---|---|
| 摄像头 CSI | Picamera2/libcamera | `rpicam-vid`（旧名 `libcamera-vid`）MJPEG 子进程，逐帧 `cv::imdecode` |
| USB/V4L2/视频文件 | OpenCV VideoCapture | `cv::VideoCapture`，同样支持 `usb:0`、`v4l2:/dev/video0`、文件 |
| 装甲板识别 | HSV → 灯条 → 几何配对 → NMS | 亮度 V 掩码 → 灯条 → 轮廓内平均颜色验证 → 几何配对 → NMS（更快，语义见优化记录） |
| 红蓝互斥 | 每帧仅一种颜色 | 同；未选颜色不做阈值/轮廓/配对 |
| 颜色切换 | CLI/键盘/UART | 同：`--color`、`r`/`b`、`SET_COLOR`+`ACK` |
| 跟踪/丢失 | alpha-beta 滤波，无效帧误差全零 | 同；`AimTelemetry` 仍按 26 字节发送 |
| UART | pyserial + 非阻塞轮询 | Linux `termios` 非阻塞读 + `poll` 写超时 |
| 配置 | Python `tomllib` 读取 TOML | 自带的聚焦 TOML 子集解析器，兼容本项目的 `config.toml` |
| 相机标定/去畸变 | 需另行标定，主程序未自动加载 | 内置 `calib` 工具；主程序自动加载 `camera.yml`，一次性建映射、逐帧去畸变后再识别 |
| 曝光调节 | 无 | 预览窗口 EV 滑块（CSI，-3.0..+3.0 EV，防抖后重启相机），配置 `[camera] exposure_ev` |
| 帧率 | 30 fps 目标 | 相机默认 `fps=60`（OV5647 640×480 上限约 62.5）；`--display-fps` 默认 30 限制 GUI 占用 |

`config.toml` 的相机/识别/跟踪/串口字段和默认值与 Python 版相同；C++ 版额外有
`[calibration]` 段（见 [相机标定与自动去畸变](docs/CALIBRATION.md)）。C++ 解析器支持本项目用到的 TOML
子集（`[section]`、`key = value`、字符串/布尔/整数/浮点/嵌套数组、`#` 注释），
不是完整 TOML 规范；未知键、类型错误、越界值都会报错。`buffer_count` 在 C++ 的
CSI 子进程路径中不生效（保留以兼容同一份配置）。

## 2. 在树莓派 4B 上构建

环境：Raspberry Pi 4B、Raspberry Pi OS 64-bit（Bookworm 或更新）、带 GUI 的
OpenCV 开发包、CMake ≥ 3.16、支持 C++17 的 g++。

```bash
# 把整个 RM_Vision_CPP 文件夹放到树莓派后
cd ~/RM_Vision_CPP

sudo apt update
sudo apt install -y build-essential cmake libopencv-dev
# 确认系统摄像头应用存在（Bookworm 通常已随系统预装）
rpicam-hello --list-cameras
command -v rpicam-vid || command -v libcamera-vid

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

构建产物在 `build/`：

- `rm-vision-cpp`：主程序
- `calib`：相机标定/拍照/自检工具（`capture`、`calib`、`synth`；不再生成棋盘格）
- `rmv_benchmark`：合成 benchmark / 演示视频
- `rmv_tests`：离线测试（CTest 一条测试可执行文件）

`libopencv-dev` 可能比较大；若只做离线开发、不显示预览，可自行构建仅含
`core,imgproc,imgcodecs,videoio,highgui,calib3d` 的 OpenCV。C++ 主程序编译需要 OpenCV
HighGUI 头文件/库（`--display` 用 `cv::imshow`）；没有显示环境时不要加 `--display`。

## 3. 运行

### 3.1 先不接电控，确认识别

```bash
cd ~/RM_Vision_CPP

# CSI 摄像头：rpicam-vid MJPEG 流 + 实时标注窗口 + 录制
./build/rm-vision-cpp --config config.toml --source csi --color red \
  --no-serial --display --record artifacts/cpp_check.avi

# 或 USB/V4L2
./build/rm-vision-cpp --config config.toml --source usb:0 --color red \
  --no-serial --display

# 录完或离线回放（逐帧打印 AIM 字段）
./build/rm-vision-cpp --config config.toml \
  --source path/to/clip.mp4 --color red --no-serial --print-telemetry
```

预览窗口按 `r` 选红、`b` 选蓝、`q`/Esc 退出（先点一下窗口获得焦点）。只用 SSH/无
桌面时去掉 `--display`，只 `--record`；切换颜色用 `--color blue` 或 UART 的
`SET_COLOR`。`--display` 在无 GUI 的 OpenCV 上会警告并自动继续无窗口运行。

### 3.2 接电控（UART）

接线、`raspi-config` 关闭串口登录 shell、启用硬件串口及 Pi 4 `dtoverlay=disable-bt`
的步骤见 [树莓派 UART 与上机补充](docs/PI_UART_SETUP.md)。简要接线：

| 树莓派物理引脚 | 信号 | 接到电控 |
|---:|---|---|
| 8 | GPIO14 / TXD | UART RX |
| 10 | GPIO15 / RXD | UART TX |
| 6 | GND | GND（必须共地） |

树莓派 UART 是 3.3 V TTL；5 V TTL 要电平转换/分压，不能接 RS-232。

```bash
./build/rm-vision-cpp --config config.toml --color red
```

默认打开 `/dev/serial0 @ 115200 8N1`，每帧发一条 35 字节 AIM。C++ termios 实现
支持常用波特率（115200、230400、460800、921600 等）；`--baud` 可覆盖。CLI 与
Python 版本参数一致：`--config`、`--source`、`--color`、`--serial`/`--no-serial`、
`--baud`、`--display`、`--display-fps`、`--no-prefetch`、`--record`、`--max-frames`、
`--print-telemetry`、`--log-level`、`--calibration`、`--no-calibration`。CSI 采集默认
开启后台预取并显示 `dropped=N`；`--no-prefetch` 可关闭预取用于 A/B 或排查。

电控端必须继续遵守协议不变量：`valid=0`、非 `TRACKING` 或超过 150 ms 未收到新
AIM 时，误差按 0 处理并清 PID 积分，不能继续使用上一帧误差。C++ 视觉端在丢失的
**当帧**就发送 `valid=0`、`error_x=error_y=0`、其余跟踪字段全零的 AIM。

### 3.3 合成 benchmark

```bash
cd ~/RM_Vision_CPP
./build/rmv_benchmark --out artifacts/cpp_benchmark
# 或指定路径
./build/rmv_benchmark --out /tmp/rmv-cpp-benchmark --frames 240
```

生成 `demo.avi`、`preview_tracking.png`、`preview_lost.png`、`metrics.json`、
`summary.txt`。`--color blue` 可测试蓝方目标，`--calibration camera.yml` 可让
benchmark 同时经过真实标定去畸变。本次开发机结果（640×480@30，
240 帧，其中 17 帧遮挡；红、蓝两种目标都通过）：

| 指标 | C++ 版结果 |
|---|---:|
| 可见帧检出率 | 100.00%（223/223） |
| 可见帧有效跟踪率 | 100.00% |
| 遮挡帧误报有效目标 | 0 |
| 无效帧带非零字段 | 0 |
| 错误颜色上报 | 0 |
| 跟踪中心相对合成真值误差 | 均值 2.36 px，P95 9.00 px，红/蓝最大 10.09/10.11 px |
| 10% 画面宽上限 | 64.0 px |
| 开发机纯处理耗时 | 红 0.14 ms / P95 0.52 ms；蓝 0.15 ms / P95 0.51 ms |
| 开发机含合成渲染吞吐 | 250.8 / 249.9 fps（红/蓝；不等于树莓派实机 FPS） |
| 使用跟踪 ROI 的帧 | 220/240（其余帧为全图搜索/回退） |

完整输出保存在 [`docs/benchmark_metrics.json`](docs/benchmark_metrics.json) 与
[`docs/benchmark_summary.txt`](docs/benchmark_summary.txt)，丢失状态预览见
[`docs/images/preview_lost.png`](docs/images/preview_lost.png)。这些数字只验证算法
和状态机在合成图上的自洽性，不代表实机识别率、闭环指向误差或 Pi 4 帧率。

带真实 `camera.yml` 的合成 benchmark（树莓派、红方）同样 100% 召回/跟踪，0
遮挡误报，定位误差均值 **2.21 px**、P95 **7.95 px**（比未去畸变好）；处理均值
**2.64 ms**（开发机 0.37 ms），主要是保留了对 ROI 的局部 `remap`。整图与 ROI 去畸变的单次 microbenchmark
为 12.44 ms 对 5.57 ms（ROI 280×210，约 19% 画面），详见优化记录。

真实视频验证使用了公开作业素材 `god-xbm/vision_homework`（红/蓝 1440×1080
平移视频、4 灯条旋转场景；缩放到 640×480 测试）。调整远处小灯条阈值后：

- 红方：3078/3653 帧检出（参考 3072），其中3066帧与参考有效中心一致，平均差0.42px、
  最大1.0px；
- 蓝方：4087/4319 帧检出（参考 4051），其中4050帧中心一致，平均差0.43px；新增检出位于
  参考标为右缘裁切的区段；
- 4 灯条旋转：293/422 帧（参考 276）；14 帧与参考选中的中心不同。放大核对这些
  帧发现画面同时有另一块完整、带数字的装甲板，本实现只是选了另一块有效板，
  不能把它们当作伪配对。该素材没有唯一目标标签，因此不计为误检。

这一组数据也促使默认 `min_bar_area` 从 24 降到 12、`min_bar_height` 从 12 降到 9、
`max_bar_aspect` 从 16 放宽到 20、`spacing_ratio_ideal` 从 1.65 调到实测的 2.40、
`max_spacing_ratio` 从 3.80 放宽到 4.00。详细数据与局限见
[优化记录](docs/OPTIMIZATION.md)。

### 3.4 相机标定与自动去畸变

使用你现有的棋盘格纸，**不再生成可打印棋盘格**。默认按 9×6 内角点、实测方格边长
19.7359 mm 写在 `config.toml` 的 `[calibration]`；如果纸的实际尺寸不同，改
`square_mm` 或命令行传 `--square-mm`。

```bash
cd ~/RM_Vision_CPP

# 1) 拍照：复用主程序的 CSI MJPEG / USB 后端；BOARD OK 时按空格保存
./build/calib capture calib_work/photos --source csi

# 2) 标定：默认在当前目录写 camera.yml 和 calib_compare.png
./build/calib calib calib_work/photos

# 3) 之后主程序自动读取 camera.yml，检测前先去畸变
./build/rm-vision-cpp --config config.toml --color red
```

- `calib` 还支持 `--output PATH`、`--compare PATH`、`--cols N`、`--rows N`、
  `--square-mm X`、`--min-images N`、拍照时 `--source usb:0` / `--width` / `--height`。
- 主程序：`[calibration] enabled=true, file="camera.yml"` 默认开启；文件不存在会警告并
  回退未去畸变画面；文件损坏或与帧分辨率不匹配会直接报错退出。临时可用
  `--calibration PATH` 指定文件、`--no-calibration` 关闭去畸变。
- 详细步骤、拍摄要求、结果判断、`synth` 自检和全部已修复问题见
  [相机标定与自动去畸变](docs/CALIBRATION.md)。

### 3.5 曝光滑块与 `run.sh`

CSI 摄像头运行 `--display` 预览时，画面底部会出现曝光滑块条，用鼠标拖动：

- 范围 `-3.0..+3.0 EV`，拖动停止约 0.35 秒后才应用，避免连续拖动反复重启相机；
  正值变亮，负值变暗，`0.0 EV` 为自动曝光默认目标。
- 实现方式是为 `rpicam-vid` 增加 `--ev` 并在防抖后重启 CSI 子进程，因此应用瞬间会有约
  0.5–1.5 秒黑屏/重连；目标会自动重捕。窗口底部 `EXP +0.0 EV` 显示当前滑块设定值。
- 默认值来自 `config.toml` 的 `[camera] exposure_ev`（默认 `0.0`）；滑块只影响本次运行，
  不会自动写回配置文件。仅 CSI 来源支持滑块，USB/视频文件和无窗口模式不显示。
- 若相机重启失败，程序恢复原曝光并继续运行，不会因为调曝光直接退出。
- 滑块是直接画在预览画面上的，不使用 OpenCV 的 Qt `createTrackbar` 控件；Qt 滑条会
  抢走键盘焦点，导致添加滑块后 `q`/Esc、`r`/`b` 无响应。这个自绘滑块只用鼠标，键盘
  焦点仍留给预览窗口；点击画面窗口后即可用键盘操作。
- 为兼容树莓派 Wayland/XWayland 下窗口焦点不稳定，`--display` 前台运行时还会把
  终端（TTY）切到非规范输入：**在启动程序的终端里直接按 `q`/`Q` 退出、
  `r`/`R` 选红、`b`/`B` 选蓝也生效**，不依赖预览窗口焦点；Ctrl+C 仍走 SIGINT，
  退出/异常时自动恢复终端设置。窗口聚焦时的快捷键同样支持大小写。后台 `run.sh start`
  的标准输入是 `/dev/null`，仍请用 `./run.sh stop` 或点击预览窗口操作。

`run.sh` 用于方便地开关程序（脚本始终以自身所在目录为工作目录；检测到图形会话时才自动加 `--display`，纯 SSH 无 `DISPLAY` 时自动按无窗口模式运行）：

```bash
cd ~/RM_Vision_CPP

./run.sh start                    # 后台启动：--config config.toml；有图形会话时自动 --display
./run.sh start --no-serial        # 追加额外参数
./run.sh start --color blue --no-serial
./run.sh status                   # 查看 PID/是否运行
./run.sh logs 100                 # 查看最近 100 行日志
./run.sh stop                     # 停止主程序及其 rpicam-vid 子进程
./run.sh restart --no-serial      # 重启
./run.sh                          # 无参数 toggle：运行中则停，否则启动
./run.sh foreground --no-serial   # 前台运行，直接看终端输出/Ctrl-C
```

运行期文件位于 `artifacts/rm-vision.pid`、`artifacts/rm-vision.log`、`artifacts/rm-vision.lock`。
`stop` 会校验 `/proc/<pid>/cmdline` 确实属于 `rm-vision-cpp`，再向独立进程组发送
SIGTERM（最多等 5 秒后升级 SIGKILL），不会误杀复用了旧 PID 的其他进程，也不会留下
占用摄像头的 `rpicam-vid`。`run.sh` 不需要 sudo，也不保存任何登录密码。

## 4. C++ 测试

```bash
ctest --test-dir build --output-on-failure
# 或直接运行，可选测试名过滤参数
./build/rmv_tests
./build/rmv_tests protocol
```

当前共 **66 个测试用例、2763 个断言**：CRC/小端帧/分帧与损坏重同步、AIM 语义
校验/黄金向量、ACK/颜色切换幂等、TOML 配置与非法值、合成装甲板正负样本/倾斜/远近、
红蓝互斥、alpha-beta 跟踪/丢失全零/重捕、UART 命令、MJPEG 分帧、视频回放、
标注录制、标定文件读写/校验、去畸变映射/尺寸不匹配、标定加载回退、曝光配置/CSI `--ev`
参数/滑块映射和 CLI 错误路径。
测试在 Windows 用 Zig C++（Clang 22/libc++）与自编译
OpenCV 4.12 以 `-Wall -Wextra -Wpedantic -Werror` 构建通过；Linux 专用源文件另做
了 `x86_64-linux-gnu` 交叉编译检查，但需在树莓派上用系统 g++ 再实机验证。

## 5. 代码结构

```
RM_Vision_CPP/
├── CMakeLists.txt
├── config.toml
├── README.md
├── run.sh                 后台启动/停止/重启/状态/日志/toggle 管理脚本
├── include/rmv/
│   ├── types.hpp          颜色/灯条/装甲板/跟踪结果/摄像头帧
│   ├── config.hpp         AppConfig 与加载/校验接口
│   ├── protocol.hpp       ArmorLink v1 编码、流解析、命令分发
│   ├── detector.hpp       HSV 灯条 + 配对 + NMS
│   ├── tracker.hpp        关联、alpha-beta、丢失状态机
│   ├── pipeline.hpp       单帧 pipeline 与颜色切换
│   ├── camera.hpp         MJPEG 分帧器、OpenCV 源、Linux CSI 子进程源
│   ├── serial_port.hpp    termios UART
│   ├── synthetic.hpp      合成装甲板场景
│   ├── overlay.hpp        标注绘制
│   ├── calibration.hpp    标定板、K/D 读写校验与预计算映射去畸变
│   ├── exposure.hpp       曝光滑块位置↔EV 映射与显示格式
│   └── cli.hpp            命令行入口
├── src/                   对应实现 + main.cpp
├── tools/benchmark.cpp    合成 benchmark 可执行文件
├── tools/calib.cpp        拍照、标定、合成自检工具（已并入 CMake）
├── tests/                 自包含测试框架 + 65 个用例
├── docs/                  协议、调参、标定手册、优化记录、UART 上机补充与预览图
├── firmware/              C99 电控协议参考与黄金向量测试
└── demo/                  C++ 版合成演示视频
```

## 6. 实现细节与已知限制

- **CSI 接入方式**：Linux 上 `--source csi` 会查找 `rpicam-vid`（旧系统为
  `libcamera-vid`），启动 `--timeout 0 --nopreview --codec mjpeg --inline --output -`
  子进程，从 stdout 按 JPEG SOI/EOI 标记分帧后交给 OpenCV 解码。关闭时发送
  `SIGTERM` 并回收子进程。若找不到命令或摄像头未接好，会抛出带排查提示的
  `CameraError` 并以非零码退出。该路径不依赖 libcamera C++ 头文件。
- **不支持的平台**：CSI 子进程方式与 termios UART 仅 Linux；Windows/macOS 上只能用
  `--no-serial` 和视频文件/USB 做离线测试。
- **未实现**：装甲板数字 OCR/大小分类、三轴 roll 正立、欧拉角/四元数通信、完整
  电控 PID/舵机控制。`error_x/error_y` 是归一化像素误差（‰），不是角度。
- **曝光滑块**：通过 `rpicam-vid --ev` 实现，应用时需要重启 CSI 子进程（非零延迟）；
  仅支持 CSI 且需要 `--display`，不持久化运行时值。
- **标定使用范围**：`camera.yml` 的 K/D 已用于主程序实时去畸变，但还没有做
  PnP/欧拉角/roll 解算；换镜头、分辨率或裁剪后要重新标定，或临时 `--no-calibration`。
- **实机调参**：默认 HSV/几何参数只在合成图上验证。请用真实摄像头录像，按
  [实机调参与验收](docs/TUNING.md) 调 `config.toml` 并实测 2 m 识别率、0.5 m/s
  闭环误差、静止抖动、丢失 3 s 和 10 min 连续运行。
- **性能**：C++ 版开发机纯处理约 0.14–0.15 ms/帧（优化前约 0.91 ms）；这只说明算法本身轻量。`rpicam-vid`
  MJPEG 编码/解码、UART、显示/录制和树莓派 CPU 会共同决定实机帧率，必须实测 ≥15 fps。
- **TOML**：仅实现项目所需子集；不要在配置里写多行字符串、内联表、日期等高级
  TOML 语法。未知字段会被拒绝，避免拼写错误静默生效。
- **Git**：完整开发历史也保存在 `C:\dsh工作区\rm-vision`；桌面副本是否带 `.git`
  取决于分发方式，以实际目录中的仓库状态为准。

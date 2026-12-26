# 相机标定与自动去畸变（C++ 版）

从这一版开始，标定不再是一个游离的单文件程序，而是工程的一部分：

- 标定算法在 `include/rmv/calibration.hpp` / `src/calibration.cpp`；
- 命令行工具是 `tools/calib.cpp`，CMake 目标名为 `calib`；
- 主识别程序 `rm-vision-cpp` 会自动加载 `camera.yml`，在送入装甲板检测器之前做去畸变。

## 1. 使用现成棋盘格纸

**已移除 `calib gen`，不再生成可打印棋盘格。** 请使用你已经打印好的棋盘纸。

默认参数来自 `config.toml` 的 `[calibration]`：

```toml
[calibration]
enabled = true
file = "camera.yml"
board_cols = 9       # 内角点列数（不是方格数）
board_rows = 6       # 内角点行数
square_mm = 19.7359  # 实测每个方格的边长，单位 mm
min_images = 8
```

`board_cols` / `board_rows` 是**内角点**数量：9×6 内角点对应 10×7 个方格。这个默认值与
之前 `calib_min.cpp` 中使用的 9×6、19.7359 mm 一致。若你的纸实际尺寸不同，用尺子
量出多个方格取平均，然后只改 `square_mm`；若内角点数量不同，同时改 `board_cols` /
`board_rows`。也可以在执行标定时临时加 `--cols N --rows N --square-mm X` 覆盖。

> 方格边长会按比例影响外参平移，但对内参 K、畸变 D 和重投影 RMS 基本没有影响；
> 仍建议填实测值，以便后续做三维/PnP 时单位正确。

曝光可在 `config.toml` 的 `[camera]` 用 `exposure_ev`（`-3.0..+3.0`，默认 `0.0`）
设置初始值，`calib capture` 同样会应用；主识别程序在 `--display` 下额外提供曝光
滑块（仅 CSI），详见 [README](../README.md#35-曝光滑块与-runsh)。曝光不影响已标定的
K/D，只要分辨率、裁剪和镜头没变，无需因为调曝光重新标定。

## 2. 重新编译

`CMakeLists.txt` 已经增加 `calib3d` 依赖和 `calib` 目标。树莓派上：

```bash
cd ~/RM_Vision_CPP
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

需要的仍然是 `build-essential cmake libopencv-dev`。编译后多出 `build/calib`。

## 3. 完整标定流程

建议在工程根目录的 `calib_work` 子目录里工作，配置文件从工程根目录读取；也可以直接从
工程根目录运行并在命令里写完整路径。

### 3.1 拍照

```bash
cd ~/RM_Vision_CPP
mkdir -p calib_work/photos

./build/calib capture calib_work/photos --source csi
```

- 输出目录会自动创建；照片以 `frame_000.jpg`、`frame_001.jpg`…… 递增保存，不会覆盖上次的照片。
- 摄像头使用与主识别程序相同的后端：`csi`（`rpicam-vid` MJPEG）或 `usb:0` /
  `v4l2:/dev/video0`；不再使用之前的 GStreamer `libcamerasrc` 管道。
- 默认摄像头分辨率/帧率/来源读取 `config.toml` 的 `[camera]`；可临时加
  `--source usb:0`、`--width 640 --height 480 --fps 30` 覆盖。
- 窗口显示 `BOARD OK` 才允许保存；空格（或 `s`）保存一帧**未标注的原始图像**，
  `q` / Esc 退出。先关闭主识别程序，避免摄像头被占用。
- 实时预览的棋盘检测已改为**轻量模式、每 0.35 秒限频**，每一帧都先刷新画面并处理
  `q`/Esc；按空格保存时才会对当前帧做一次准确的 `EXHAUSTIVE|ACCURACY` 校验，校验
  不通过不会保存。这样避免旧版每帧跑最重的角点检测导致树莓派 4 上预览卡顿、按键
  延迟、看起来按 `q` 退不出去。若键盘没反应，请先点一下摄像头预览窗口让它获得焦点。
- 需要用 SSH 转发 X11 或接显示器；无 GUI 时改用系统 `rpicam-still` 拍照到该目录：

```bash
cd ~/RM_Vision_CPP
for i in $(seq -w 1 20); do
  read -r -p "摆好第 $i 个姿态后按回车拍照..."
  rpicam-still -n --width 640 --height 480 -t 800 -o "calib_work/photos/manual_$i.jpg"
done
```

拍照要求：

- 至少 15 张，建议 20～30 张；所有照片同一分辨率（与主程序实际使用分辨率一致）。
- 棋盘格完整入镜、占画面约 50%～80%，对焦清楚、光照均匀。
- 覆盖画面四角、中心、远近和不同倾斜/旋转；不要只拍同一角度。
- 不能用带标注/裁剪/放大/翻转的图片。
- 支持 `.jpg`、`.jpeg`、`.png`、`.bmp`，扩展名不区分大小写。

### 3.2 计算并保存

```bash
cd ~/RM_Vision_CPP
./build/calib calib calib_work/photos \
  --output camera.yml \
  --compare calib_work/calib_compare.png
```

- 默认输出路径是当前目录 `camera.yml`，默认对比图是当前目录 `calib_compare.png`；
  上面的命令把它们明确写到了工程根目录和 `calib_work`。
- 工具会自动创建输出文件所需的父目录。
- 会打印成功/跳过数量、不可读/无棋盘格/分辨率不一致分类计数、RMS、K、D 和每个视图的
  RMS；若某张图的 RMS 明显偏高会提示重拍该姿态。
- **主程序只自动读取当前工作目录下配置里的 `camera.yml`**。因此推荐把
  `--output camera.yml` 放在工程根目录，并从工程根目录启动主程序；如果放到别处，
  主程序加 `--calibration 路径`。

判断结果：

- `RMS < 0.5 px` 很好，`0.5～1 px` 可用，`> 1 px` 建议重拍；但低 RMS 不等于覆盖充分，
  仍要看每视图 RMS 和 `calib_compare.png`（左原图 / 右去畸变）。
- 640×480 下 `fx/fy` 应相近，`cx/cy` 应在图像中心附近；偏离太大可能是角点数/分辨率
  设置不对或数据太差。

### 3.3 可选自检 `synth`

```bash
./build/calib synth calib_work/synth
./build/calib calib calib_work/synth --output calib_work/synth_camera.yml \
  --compare calib_work/synth_compare.png
```

`synth` 只在内部绘制合成棋盘并生成 14 张自检图，不是可打印棋盘格，也不代表实机精度。
它用四个外角投影后做透视变换，畸变模型并不严格作用于每个内角点，所以即使 14 张里只
成功检测 12 张、恢复的 fx/cx 与真值有偏差，也属正常；它只验证角点检测和标定流程能跑通。

## 4. 主识别程序如何自动使用标定

`config.toml` 默认：

```toml
[calibration]
enabled = true
file = "camera.yml"
```

主程序启动时：

1. `enabled=true` 时尝试读取 `file` 指定的标定文件。
2. 文件存在且格式/尺寸有效：验证 `image_width/image_height`、K/D 数值合法性；用
   `initUndistortRectifyMap` **只初始化一次**映射表，之后每帧用 `cv::remap` 去畸变，
   再送给装甲板检测、跟踪、标注和 UART。不会每帧重新调用 `cv::undistort` 造成额外开销。
3. 文件不存在（例如还没标定）：打印警告，**回退到未去畸变原始画面**，主程序继续运行。
4. 文件存在但格式错误、字段缺失/非法，或读入的帧分辨率与 `camera.yml` 不一致：
   **直接报错退出（退出码 2）**，避免悄悄使用错误参数。

命令行覆盖：

```bash
# 显式指定标定文件；找不到或无效会报错
./build/rm-vision-cpp --config config.toml --calibration camera.yml

# 本次关闭去畸变（调试/对比/标定文件有问题时）
./build/rm-vision-cpp --config config.toml --no-calibration

# 或永久关闭：config.toml 里 [calibration] enabled=false
```

注意事项：

- **分辨率必须匹配**：`camera.yml` 的 `image_width/image_height` 必须等于实际送进去畸变
  的帧尺寸；换分辨率、换摄像头、改裁剪/缩放后要重新标定，或暂时 `--no-calibration`。
- 去畸变保持原始像素坐标系（输出用同一个 K），所以中心误差仍按画面中心和原来的
  ‰ 定义计算；画面边缘可能出现少量黑色填充区域，目标太靠边时注意视场损失。
- 标注框、录制视频、轨迹跟踪都使用去畸变后的帧；未去畸变画面只在标定缺失或
  `--no-calibration` 时出现。
- 标定结果用于改善镜头畸变；目前 `K/D` 已加载进主程序，但还没有做 PnP/角度/四元数
  解算，`camera.yml` 是后续做位姿估计的基础。
- 不同摄像头的标定文件不要混用；如用 USB 摄像头，应重新拍对应分辨率的照片标定。

## 5. 本版修复的原有问题

- 删除 `calib gen` 和 A4 棋盘格排版生成代码（不再生成 `chessboard.png`）。
- 标定参数集中到 `[calibration]`，命令行可覆盖；默认值按现有 9×6、19.7359 mm 纸。
- 拍照复用主程序 `createCameraSource`（CSI MJPEG / V4L2 / USB），不再依赖 GStreamer。
- 拍照目录自动创建，文件编号不覆盖旧图；写图失败会报错；无 GUI 给出明确提示。
- 标定目录自动识别大小写扩展名，固定排序；支持目录内混合格式，但不同分辨率的图会被
  跳过并计数，不会悄悄用错误尺寸。
- 最少有效图片数可配置（默认 8，建议 15～30），输出每个视图的 RMS 并提示异常姿态。
- 标定结果 `camera.yml` 只写到指定路径，父目录自动创建；对比图同样可指定路径。
- 主程序真正消费标定：一次性预计算映射、逐帧去畸变后再检测；缺失文件安全回退，
  损坏/尺寸不匹配明确报错，并提供 `--calibration` / `--no-calibration` 控制。
- 移除了原提示里无意义的 `main3.cpp`；代码拆到可复用的 `rmv::Undistorter` /
  `CalibrationReport` API。

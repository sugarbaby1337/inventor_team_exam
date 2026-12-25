# C++ 版树莓派 UART 与上机补充

C++ 版的依赖安装、CMake 编译与运行命令见 [README.md](../README.md)。本文只补充
Raspberry Pi OS 上启用 UART、接线、摄像头检查和常见故障；命令都在树莓派终端执行。

## 1. 确认 CSI 摄像头

```bash
rpicam-hello --list-cameras           # 旧镜像可能叫 libcamera-hello
rpicam-still -o /tmp/camera_test.jpg --width 640 --height 480 --timeout 1000
command -v rpicam-vid || command -v libcamera-vid
```

- 应看到 `Available cameras` 和 `imx...` 条目；看不到时先断电重插 CSI 排线，Pi 4
  普通 Camera Module 优先接 CAM0。不要带电插拔排线。
- Bookworm 使用 libcamera/rpicam 栈，不要启用旧 `start_x=1` 相机驱动，也不要混用
  `raspistill` 旧教程。
- C++ 的 `--source csi` 依赖 `rpicam-vid`（旧系统为 `libcamera-vid`）输出 MJPEG。
  Bookworm 通常随系统预装；若命令不存在，检查系统的摄像头应用软件包。
- USB 摄像头用 `--source usb:0` 或 `--source v4l2:/dev/video0`；先运行
  `v4l2-ctl --list-devices` 找设备节点。

## 2. 启用 UART（关闭登录 shell、保留硬件串口）

```bash
sudo raspi-config
```

进入 `3 Interface Options` → `I6 Serial Port`：

1. “Would you like a login shell to be accessible over serial?” 选 **No**。
2. “Would you like the serial port hardware to be enabled?” 选 **Yes**。

重启后确认：

```bash
ls -l /dev/serial0
cat /boot/firmware/cmdline.txt       # 不应再有 console=serial0,115200
groups "$USER"                       # 应包含 dialout
```

不在 `dialout` 组时：

```bash
sudo usermod -aG dialout "$USER"
```

重新登录或重启后生效。

### 建议启用 Pi 4 完整 UART（PL011）

在 `/boot/firmware/config.txt`（旧镜像 `/boot/config.txt`）末尾追加：

```ini
[all]
dtoverlay=disable-bt
```

保存并重启。这会关闭蓝牙，把 PL011 留给 GPIO14/15 的 UART；如果还需要蓝牙，可先
不添加，遇到高波特率不稳定时再尝试。确认串口控制台登录服务没有占用 UART。

## 3. 接线

| 树莓派物理引脚 | 信号 | 方向 | 接到电控 |
|---:|---|---|---|
| 8 | GPIO14 / TXD | 输出 | 电控 UART **RX** |
| 10 | GPIO15 / RXD | 输入 | 电控 UART **TX** |
| 6 | GND | — | 电控 GND（必须共地） |

TX/RX 交叉，GND 相连。树莓派 UART 是 **3.3 V TTL**：5 V TTL 要电平转换或分压，
不能直接接 RS-232 的 ±12 V。舵机大电流不要从 GPIO 取电，舵机电源与逻辑电源按
电控方案设计并共地。上电前用万用表确认 3.3 V 与 GND，不要带电改线。

## 4. 首次运行与 UART 检查

按 [README.md](../README.md) 完成构建后：

```bash
cd ~/RM_Vision_CPP

# 先不接电控：离线/摄像头识别 + 预览 + 录制
./build/rm-vision-cpp --config config.toml --source csi --color red \
  --no-serial --display --record artifacts/check.avi

# 逐帧打印 AIM 字段（检查颜色/坐标/丢失状态）
./build/rm-vision-cpp --config config.toml --source csi --color red \
  --no-serial --print-telemetry

# 接电控：默认 /dev/serial0 @ 115200 8N1
./build/rm-vision-cpp --config config.toml --color red
```

启动日志应包含：

```text
INFO rm_vision: 启动: source=csi 640x480 target=RED serial=/dev/serial0@115200 display=off
```

电控端协议实现见 [PROTOCOL.md](PROTOCOL.md) 和
[`firmware/rm_vision_link.h`](../firmware/rm_vision_link.h)。电控发 `SET_COLOR`
后视觉端先回 `ACK`，下一帧开始只使用新颜色；`valid=0`、非 `TRACKING` 或超过
150 ms 未收到新 AIM 时，电控必须按 0 误差处理并清 PID 积分。

## 5. 常见故障

| 现象 | 优先检查 |
|---|---|
| `找不到 rpicam-vid 或 libcamera-vid` | 系统摄像头应用是否安装；`command -v rpicam-vid`；先运行 `rpicam-hello --list-cameras` |
| CSI 视频流结束 / 启动失败 | 排线方向、是否断电重插、是否被其他进程占用（`pgrep -af rpicam`） |
| 找不到 OpenCV（CMake `find_package`） | 是否安装 `libopencv-dev`；`pkg-config --modversion opencv4` 检查；CMake 可传 `-DOpenCV_DIR=...` |
| `当前 OpenCV 无法打开窗口` | 当前 OpenCV 无 GUI 或没有显示环境；去掉 `--display`，改用 `--record` 拷回电脑看 |
| 串口打不开 / Permission denied | `/dev/serial0` 是否存在、`groups` 是否有 `dialout`、改完是否重新登录、串口登录 shell 是否关闭 |
| 串口乱码 / CRC 全错 | 是否共地、TX/RX 是否交叉、电控是否为 3.3 V TTL、两端是否 115200 8N1、是否尝试 `dtoverlay=disable-bt` |
| 电控收不到 ACK | 电控编码的 `seq`/CRC/payload 是否正确；可先用原仓库 `firmware/test_link.c` 验证；视觉端是否运行 |
| 识别不到/乱跳 | 先录原始视频并用真实画面按 [TUNING.md](TUNING.md) 调 HSV、曝光和几何；不要把合成 benchmark 参数当成实机结论 |
| 帧率低 | 关预览/录制、降低分辨率，实测 `--print-telemetry` 的 `seq`/`t` 到达速率；开发机 FPS 不代表 Pi 4 |
| 目标丢失后舵机来回摆 | 电控是否在无效帧/超时时仍使用旧误差或保留 PID 积分；检查机械间隙、供电与舵机死区 |

## 6. 验收边界

C++ 版和 Python 版一样，只覆盖视觉、跟踪和 UART 遥测；不含装甲板数字 OCR、三轴
roll 正立、欧拉角/四元数解算、舵机 PWM/PID 或供电机械。代码在开发机上通过离线
测试和合成 benchmark，但尚未在真实树莓派 4B、实际摄像头、实际装甲板和电控上验证。
请按 [TUNING.md](TUNING.md) 录制实机数据并完成识别率、帧率、丢失 3 s、0.5 m/s
横移、1 min 静止抖动和 10 min 连续运行验收。

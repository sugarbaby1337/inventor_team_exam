# 性能与识别优化记录（2026-12-26）

本轮目标：在 **Raspberry Pi 4B + OV5647（640×480）+ OpenCV 4.10** 的现有条件下，
先提高每帧处理速度，再在合成场景和边界用例上保持/提高识别准确度。

## 1. 基线备份

- 源码快照：`C:\dsh工作区\backups\RM_Vision_CPP_baseline_20261226-2241.tar.gz`
- SHA-256：`6352cb15dcf567a8c2aa251bd47146f8932971134d9989e44f950de0ff3806be`
- 本地/目标仓库基线标签：`optimization-baseline-20261226`
- 基线内容：曝光滑块、`run.sh`、终端热键、标定/去畸变和快速采集修复之后，
  本页优化开始之前的版本（桌面 commit `d0d2735`，目标 clone commit `52b04a9`）。

## 2. 参考的公开 RoboMaster 视觉方案

参考只取适合当前硬件/传统 CV 的思路，不引入 ROS2、深度学习模型或新依赖：

- [chenjunnn/rm_vision](https://github.com/chenjunnn/rm_vision) 及其
  [rm_auto_aim](https://github.com/chenjunnn/rm_auto_aim)（研究时 clone 的
  rm_auto_aim commit `f244d0e296327d73171311ec50bf5f88856077b1`）：
  `armor_detector/src/detector.cpp` 用**灰度亮度二值化**提取亮灯条候选，在候选 ROI
  内用 `sum_r > sum_b` 判颜色，并用 `containLight` 拒绝两灯之间夹着第三根灯条的
  跨灯配对；数字分类只在已有装甲板候选时运行。
- [yohoten/RM-Armor-Visor](https://github.com/yohoten/RM-Armor-Visor)（README 标注
  SEU 参考；研究时 commit `d7560155b503ee5eae2a25996b6d0311100611bd`）：
  分层的灯条形状筛选、`isLightBarSimplified` 的高 FPS 分支、轮廓内颜色复核；
  该方案用 `fitEllipse`/solidity，本实现为保持低延迟和既有参数语义未采用椭圆拟合。

这些方案共同的核心是：**先做便宜的亮度候选，只对少量候选做颜色和几何验证**。

## 3. 本轮的代码改动

### 3.1 亮度掩码替代全图 HSV 双阈值

旧实现每帧依次执行 `BGR2HSV`、两个全图 `inRange`（红灯包含两段色相）、
`bitwise_or` 和形态学闭运算。新实现：

1. 提取 `max(B, G, R)` 作为亮度 V（与旧 HSV 的 V 语义一致）；
2. 用原先的 `minValue` 阈值得到亮灯条候选；
3. 灯条几何筛选通过后，先在轮廓内部求平均 BGR 做快速颜色验证；如果平均颜色没有
   通过（典型情况是 LED 中心过曝发白拉低平均饱和度），再对候选 ROI 做原 HSV 阈值
   的逐像素统计，`min_color_fraction`（默认 0.20）以上像素命中色相/饱和度/亮度即可，
   兼顾过曝真实灯条和白色背景过滤；
4. 预计算形态学核，避免每帧重新分配。

这样移除了每帧全图的 HSV 转换与两段色相阈值；对真实场景的亮度白色背景/反光，
轮廓内饱和度不足会被颜色验证过滤。HSV 配置字段保持原含义。

真实样图验证时又发现：LED 中心过曝会拉低整个轮廓的**平均饱和度**。旧 HSV 掩码
路径在这张图能找到 1 根灯条，只做平均颜色判断的中间版本反而 0 根；因此最终采用
“均值快速通过 → 否则逐像素比例”的两级验证。`min_color_fraction=0.20` 是新增的
可调配置，并在 C++ 测试中加入带 MIT 归属的真实相机样图（见 `tests/fixtures`）。

### 3.2 第三根灯条约束

新增 `pairContainsThirdBar`：候选左右灯条的联合包围框内若还有另一根已通过几何
筛选的灯条，则不允许把当前两根配成装甲板。阻止“跳过中间灯条”的误配对；
相邻灯条仍能正常配对。

### 3.3 固定点去畸变映射

`Undistorter` 的 `initUndistortRectifyMap` 从 `CV_32FC1` 改为 `CV_16SC2/CV_16UC1`
固定点映射，仍用 `cv::remap(INTER_LINEAR)`。这是 OpenCV 在 ARM 上的标准快速路径，
保持亚像素插值；Pi 4 上独立 microbenchmark 从约 5.5 ms 降到 4.4 ms/帧，
实际带相机负载的 profile 中 `remap` 从约 10–12 ms 降到约 5–11 ms（受供电/CPU 波动影响）。

### 3.4 采集默认 60 fps

OV5647 在 640×480 模式最高约 62.5 fps。优化后处理时间有富余，因此把
`config.toml` 默认 `fps` 从 30 改为 60，`rpicam-vid --framerate 60` 实测有效。
校准分辨率、裁剪和已标定的 K/D 不变，不需要重标定；低光下曝光/增益会自动调整，
如果运动模糊/噪点或供电余量不足，改回 45 或 30 对比即可。

### 3.5 预览绘制限频

即使检测在 60 fps，`imshow` + `annotateFrame` 的 Qt 绘制开销也会占满 CPU。
新增 `--display-fps N`（默认 30，范围 1..120）：

- 检测、跟踪、UART 仍按相机/处理帧率逐帧运行；
- 只有预览标注 + `imshow` 按最高 30 Hz 更新；`cv::waitKey(1)` 仍每帧调用，
  鼠标曝光条和 `q/r/b` 按键事件不会被跳过。

另修复了之前窗口焦点/键盘问题的相关代码（自绘曝光条、终端 TTY 热键、大小写键等）。

### 3.6 预测 ROI 检测与全图回退

跟踪稳定后，下一帧不再从整幅 640×480 图像找灯条：

- `TargetTracker::searchRegion` 用上一帧中心、速度和尺寸预测位置，取一个包含
  **1.6×宽、1.9×高**（下限 120×72 px，并加速度不确定性余量）的 ROI；
- `ArmorDetector::detectInRoi` 只对 ROI 做亮度检测，并把返回的灯条/装甲板坐标
  平移回全局坐标；
- ROI 中没有检出装甲板时，**立即回退一次全图检测**；目标突然跳到 ROI 外、短暂
  遮挡后重捕、颜色切换等场景不会被丢帧；
- ROI 达到整帧 85% 以上时不使用 ROI，避免无意义的裁剪。

合成 benchmark 中 240 帧有 220 帧走 ROI；平均处理耗时从约 0.67 ms 降到 0.30 ms，
定位误差和 100% 召回率完全不变。树莓派合成 benchmark 的纯处理从 2.82 ms 降到 0.95 ms。
ROI 只改变搜索范围，不改变颜色阈值、配对几何、跟踪器参数或 UART 协议。

### 3.7 ROI 局部去畸变

只缩小检测 ROI 还不够：全图去畸变仍是最大的单帧成本。新增
`Undistorter::applyRoi`，直接对预计算固定点地图的 ROI 切片做 `remap`；地图包含
绝对源坐标，输出与整图 `undistort` 后裁同一矩形逐像素一致（测试断言 NORM_INF=0）。
`VisionPipeline::process` 现在可选择携带 `Undistorter`：

- 当跟踪 ROI 可用且本帧不需要预览/录制图时，只去畸变 ROI，再对该 ROI 做检测，
  坐标平移到全局；
- ROI 检测失败时，回退为整幅去畸变 + 全图检测；
- 预览限频到 `--display-fps`（默认 30）或需要 `--record` 的帧，才生成完整去畸变图，
  `ProcessResult.processedImage` 只在请求时返回；
- 没有标定、无 ROI、`--no-calibration` 时保持原整图路径。

Pi 4 microbenchmark（`camera.yml`，640×480）：整图 `apply` 12.44 ms，
ROI 280×210 的 `applyRoi` 5.57 ms，约降到 45%（ROI 为约 19% 画面，固定每调用
开销使其不按面积完全线性）。带真实标定的合成 benchmark 仍 100% 召回/跟踪；定位
误差均值从 2.36 px 降到 2.21 px、P95 从 9.00 降到 7.95 px，处理均值 3.54 ms
（树莓派，主要花在局部 remap），未标定 ROI 路径仍为 0.95 ms。

## 4. 实测对照

所有数据都是本机或本树莓派的合成/真实相机空场景测试；**不是实机装甲板识别率、
闭环误差或比赛胜率证明**。树莓派型号为 Pi 4B（aarch64），OV5647，Debian 13，
OpenCV 4.10，libcamera v0.8.0。

| 项目 | 基线（30 fps） | 优化后 |
|---|---:|---:|
| 开发机合成 benchmark 纯处理 | 0.91 ms（P95 1.24） | 红 0.30 ms / P95 0.80；蓝 0.28 ms / P95 0.75 |
| 树莓派合成 benchmark 纯处理 | 5.26 ms（P95 10.56） | 红/蓝 0.95 ms / P95 3.08 |
| 树莓派真实相机 profile：detect | 8.53 ms | 3.74 ms（30 fps 对照）/6.46 ms（60 fps 高负载） |
| 树莓派真实相机 profile：undistort | 10.29 ms | 5.35 ms（30 fps 对照）/11.11 ms（60 fps 高负载） |
| 树莓派 live 240 帧，无预览 | 24.2 fps | 31.9–39.3 fps（多次测量） |
| 树莓派 live 240 帧，带预览 | 14.1 fps | 18.4–38.2 fps（供电状态波动很大） |

合成 benchmark（240 帧，17 帧遮挡，红/蓝均跑）：

- 检出率 100%、可见帧有效跟踪 100%、遮挡帧误报 0、错误颜色上报 0；
- 定位误差仍为均值 2.36 px、P95 9.00 px，说明优化没有牺牲当前合成场景的精度；
- `rmv_benchmark --color blue` 已加入；红蓝均 ALL PASS。
- C++ 测试从 58 个 / 2685 断言，增加到 **65 个 / 2754 断言，0 失败**。
  新增 ROI 预测/越界裁剪、ROI 内检测坐标回填、目标大跳全图回退、ROI 局部去畸变
  逐像素等价、整图/ROI 返回条件、第三根灯条拒绝、亮白色干扰物颜色验证、真实过曝
  红方样图、`--display-fps` 校验等测试。

### 真实相机样图

使用 `chenjunnn/rm_auto_aim/armor_detector/docs/raw.png`（338×190，真实红方 4 号装甲板，
未缩放、未做前处理）做回归检查：

- 旧 HSV 路径：`bars=1, armors=0`（漏配对）；
- 平均颜色版本：`bars=0, armors=0`（真实过曝导致平均饱和度只有约 95.6，小于默认 100）；
- 最终逐像素比例回退版本：`bars=2, armors=1`，`cx=165.2, cy=96.0,
  size=244.0×97.0, confidence=0.91`，耗时约 1.1 ms（Pi 4）。

这张样图已经作为 MIT 归属的回归夹具保存，测试会阻止未来的颜色验证退化。

### 重要硬件问题：欠压

测试期间树莓派 dmesg 反复出现 `Undervoltage detected!`，`vcgencmd get_throttled`
为 `0x50000`（已有欠压/降频记录），桌面也显示低电压警告。因此上表的
18.4–38.2 fps 差异很大一部分是**电源欠压触发 CPU 降频**，不能把峰值当作稳定帧率。
请使用正规 5V/3A 以上电源和短而粗的 USB-C 线；修复供电前建议树莓派上把
`config.toml` 的 `fps` 设 45 或 30，并重新记录 10 分钟 FPS/温度/欠压次数。

## 5. 后续仍可做的方向

- 用真实装甲板/场地录像做逐帧标注，验证亮度掩码、颜色验证和第三灯约束的
  召回/误检变化，而不是只依赖合成图；
- 在供电稳定后测试 60 fps 的长期稳定性，再决定是否保留 60 默认值；
- 给 `rmv_benchmark` 增加不同噪声、曝光、多目标和灯条干扰场景；
- 评估并行化 imdecode/remap/detect、预取下一帧或使用更轻的预览图；
- 评估灯条拟合/几何校正等精度改进，但必须和实际召回率一起验证。

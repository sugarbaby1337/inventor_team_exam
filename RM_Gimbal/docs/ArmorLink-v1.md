> 本页依据 [视觉组原版接口说明](../../RM_Vision_CPP/docs/PROTOCOL.md) 整理，适配本仓库的文件位置、构建命令和 C++ 源码名称。第 4 节为示例伪代码，电控固件还会拒绝重复和倒序帧。实际接法和调试步骤见 [联调说明](视觉协议.md)。

# ArmorLink v1：树莓派视觉端 ↔ 电控端 UART 协议

这份文档是视觉端代码与电控端固件之间的接口约定，Python 版与 C++ 版使用同一协议。
C++ 视觉端实现见 [src/protocol.cpp](../../RM_Vision_CPP/src/protocol.cpp)，电控端可直接参考
[`core/rm_vision_link.h`](../core/rm_vision_link.h)。

## 1. 物理层与串口参数

| 项目 | 约定 |
|---|---|
| 设备 | 树莓派 `/dev/serial0`，电控对应 UART RX/TX |
| 参数 | `115200 8N1`，无流控，默认配置可改 |
| 默认周期 | 每处理完一帧发送一条 `AIM`，通常 30 Hz |
| 字节序 | 所有多字节整数均为 **小端序（little-endian）** |
| 电平 | 树莓派 UART 为 3.3 V TTL；两端必须共地 |

通信是**双向**的：视觉端持续发 `AIM` 遥测；电控端可在任意时刻发
`SET_COLOR` 或 `PING`，视觉端逐条回 `ACK`。

> 接线与树莓派串口启用步骤见 [视觉工程的串口设置](../../RM_Vision_CPP/docs/PI_UART_SETUP.md)（该文档以 4B 为例，请先核对 3B）。不要把 5 V TTL 直接接到
> 树莓派 GPIO；不要把 TTL UART 接到 RS-232 电平。

## 2. 帧格式

```
偏移  长度  字段
0     2     SOF = A5 5A
2     1     version = 0x01
3     1     type（消息类型）
4     2     seq（命令序号 / AIM 帧序号低 16 位）
6     1     payload_len（0..64）
7     N     payload
7+N   2     CRC16（小端序）
```

- `payload_len` 最大 64，完整帧最大 73 字节。
- CRC 为 **CRC-16/CCITT-FALSE**：多项式 `0x1021`，初值 `0xFFFF`，输入/输出均不反射，
  结果不异或。覆盖范围是 `version` 到 `payload` 末尾，**不包含** SOF 和 CRC 本身。
- 校验值：`crc16("123456789") = 0x29B1`。
- 接收端在字节流中搜索 `A5 5A`；版本/长度非法或 CRC 失败时丢弃当前首字节并继续
  向后重新同步，不能直接丢弃整段缓冲区。
- 未知 `type` 的合法帧由协议层交给上层；对未知命令视觉端会回 `ACK(UNSUPPORTED)`。

## 3. 消息类型

| type | 名称 | 方向 | payload 长度 | 说明 |
|---:|---|---|---:|---|
| `0x01` | `AIM` | 视觉 → 电控 | 26 | 每帧目标状态与云台误差 |
| `0x10` | `SET_COLOR` | 电控 → 视觉 | 1 | 切换唯一识别的敌方颜色 |
| `0x11` | `PING` | 电控 → 视觉 | 0 | 连通性探测 |
| `0x80` | `ACK` | 视觉 → 电控 | 2 | 命令应答，`seq` 原样回显 |

### 3.1 `SET_COLOR`（`0x10`）

payload 仅 1 字节：

| 值 | 颜色 |
|---:|---|
| `0x01` | 红方装甲板 |
| `0x02` | 蓝方装甲板 |

- 收到合法值：更新当前唯一识别颜色，**清空旧颜色的灯条、滤波器和目标 ID**，返回
  `ACK(OK)`。从下一帧起只对该颜色做 HSV 阈值、灯条提取与配对。
- 重复发送当前相同的颜色：返回 `ACK(OK)`，但**不重置**跟踪状态，避免重传打断跟踪。
- `0x00`、`0x03` 或长度不为 1：返回 `ACK(BAD_ARGUMENT)`，当前颜色不变。
- 建议电控端重传直到收到相同 `seq` 且 `acked_type=0x10` 的 `ACK`；超时建议 50 ms、
  最多 3 次。

### 3.2 `PING`（`0x11`）

payload 为空。视觉端返回 `ACK(OK)`；payload 非空则 `ACK(BAD_ARGUMENT)`。

### 3.3 `ACK`（`0x80`）

payload 2 字节：

| 偏移 | 字段 | 值 |
|---:|---|---|
| 0 | `acked_type` | 被应答命令的 `type`；未知类型原样回填 |
| 1 | `result` | `0=OK`，`1=BAD_ARGUMENT`，`2=UNSUPPORTED` |

帧头的 `seq` 必须与被应答命令相同。视觉端对 `AIM`/`ACK` 回环帧静默忽略，避免 ACK 风暴。

### 3.4 `AIM`（`0x01`）payload：26 字节

固定布局 `<IIHBBBBHHHHhh>`，字段如下：

| 偏移 | 大小 | 类型 | 字段 | 单位/范围 | 说明 |
|---:|---:|---|---|---|---|
| 0 | 4 | u32 | `uptime_ms` | ms，可回绕 | 从首帧时间起算的单调时间，仅用于诊断/序号连续性 |
| 4 | 4 | u32 | `frame_seq` | 0..2³²−1 | 每处理一帧加 1；帧头 `seq` 取其低 16 位 |
| 8 | 2 | u16 | `target_id` | 1..65535；无效时 0 | 同一段连续跟踪保持；丢失超时后重新分配 |
| 10 | 1 | u8 | `state` | 0/1/2 | `0=SEARCHING`，`1=TRACKING`，`2=LOST` |
| 11 | 1 | u8 | `color` | 1/2 | 当前唯一激活颜色：`1=红`，`2=蓝`；无效帧也保留 |
| 12 | 1 | u8 | `confidence` | 0..100 | 当前帧几何匹配置信度 × 100 后取整；无效时 0 |
| 13 | 1 | u8 | `flags` | bit0 | bit0=`valid`；其他位必须为 0 |
| 14 | 2 | u16 | `center_x` | px | 滤波后目标中心 x；无效时 0 |
| 16 | 2 | u16 | `center_y` | px | 滤波后目标中心 y；无效时 0 |
| 18 | 2 | u16 | `width` | px | 滤波后装甲板外接框宽；无效时 0 |
| 20 | 2 | u16 | `height` | px | 滤波后装甲板外接框高；无效时 0 |
| 22 | 2 | i16 | `error_x` | ‰，−1000..1000 | 水平居中误差，见下方符号约定；无效时 0 |
| 24 | 2 | i16 | `error_y` | ‰，−1000..1000 | 垂直居中误差；无效时 0 |

#### 归一化误差

设图像宽 `W`、高 `H`（默认 640×480）：

```
error_x = round(clamp((center_x - W/2) / (W/2), -1, 1) × 1000)
error_y = round(clamp((center_y - H/2) / (H/2), -1, 1) × 1000)
```

坐标与符号采用图像坐标：

- `error_x > 0`：目标在画面中心**右侧** → 云台应向右转（增大偏航角）。
- `error_x < 0`：目标在中心左侧 → 云台应向左转。
- `error_y > 0`：目标在中心**下方** → 云台应向下俯（具体 PWM 增减由电控按安装方向决定）。
- `error_y < 0`：目标在中心上方 → 云台应向上仰。
- `|error| = 1000` 表示目标中心在对应半幅的最外侧，不是角度值。

位姿控制闭环由电控完成；视觉端输出的是测量误差，不直接输出舵机 PWM。

#### 有效/无效帧的不变量

`valid=1` 时必须满足：`state=TRACKING`、`target_id≠0`、`confidence∈[0,100]`、
`|error_x|,|error_y|≤1000`。该目标必须由**当前帧**检测到。

`valid=0` 时必须满足：`state∈{SEARCHING,LOST}`，且 `target_id/confidence/center_x/
center_y/width/height/error_x/error_y` **全为 0**；只有 `color` 保留当前颜色。

视觉端在目标丢失的**当帧**就发出这种全零无效帧，而不是继续发上一帧的误差。短时间
（默认 0.25 s）内部保留速度用于重新捕获同一 `target_id`，但对外仍为无效；超过窗口后
重新分配 ID。`SEARCHING` 表示本次选色后从未锁到目标；`LOST` 表示曾经锁到后又丢失。

## 4. 电控端如何使用（必须遵守）

以下是保证“目标丢失时不产生自激振荡”的参考逻辑，不是唯一实现：

```c
/* 每收到一条 CRC 正确的 AIM 就刷新最新值。 */
static rmv_aim_t latest;
static uint32_t last_aim_ms;

void on_aim(const rmv_aim_t *aim)
{
    latest = *aim;
    last_aim_ms = millis();
}

/* 放到 100 Hz 或 50 Hz 的控制周期中调用。 */
void gimbal_control_step(void)
{
    bool fresh = (uint32_t)(millis() - last_aim_ms) <= 150u;

    if (latest.valid && latest.state == RMV_STATE_TRACKING && fresh) {
        float ex = (float)latest.error_x / 1000.0f;  /* +: target right */
        float ey = (float)latest.error_y / 1000.0f;  /* +: target lower */
        /* PID 的积分项只允许在 valid 时累积，输出限幅；符号按你的云台安装方向确定。 */
        float yaw_delta   = pid_yaw_update(ex);      /* 向右转通常为正 */
        float pitch_delta = -pid_pitch_update(ey);   /* 向下看时，按舵机安装取反 */
        set_servo_target(yaw_center + yaw_delta, pitch_center + pitch_delta);
    } else {
        pid_yaw_reset();
        pid_pitch_reset();
        /* 关键：不要保留上一帧误差；不要用旧 target/旧积分继续追。 */
        set_servo_target(yaw_center, pitch_center);  /* 或电控自行选择安全的保持策略 */
    }
}
```

安全要求：

1. `flags.valid == 0` 或 `state != TRACKING`：立即把误差视为 0，清 PID 积分，停止追逐；
   不要使用上一帧的 `error_x/error_y`。
2. 超过 **150 ms** 没收到新的合法 AIM（UART 断线/视觉卡死）：同样按无目标处理。不要依赖
   视觉端定时发送无效帧，因为视觉端本身也可能异常退出。
3. PID 积分仅在有效帧累积并做抗饱和；输出限幅和舵机速度限制由电控负责。手动模式优先时
   忽略视觉误差。
4. `error` 是归一化像素误差，不是角度。可先用比例控制，再按实机响应加微分/积分；若需要
   角度换算，需要摄像头 FOV 与标定，本协议不假设 FOV。
5. 切换颜色时旧 `target_id` 会消失；电控应把新 ID 当作新目标，但连续跟踪逻辑不必依赖
   ID 相等，只依赖 `valid/state`。
6. 电控端如果实现 CRC 重同步，务必与视觉端一致：CRC 错只丢首字节再搜 SOF，不能把后面
   同一缓冲区里的合法帧一起丢掉。

## 5. 示例帧（小端序）

| 含义 | 完整帧 hex |
|---|---|
| `PING(seq=0x1234)` | `A5 5A 01 11 34 12 00 3A AA` |
| `SET_COLOR(seq=1, BLUE)` | `A5 5A 01 10 01 00 01 02 2D 2A` |
| `ACK(seq=1, SET_COLOR, OK)` | `A5 5A 01 80 01 00 02 10 00 CD 5A` |
| `AIM(seq=42, 红色, id=3, 有效, cx=333, cy=240, w=86, h=46, ex=+41‰, ey=−2‰)` | `A5 5A 01 01 2A 00 1A E8 03 00 00 2A 00 00 00 03 00 01 01 5F 01 4D 01 F0 00 56 00 2E 00 29 00 FE FF 7D 38` |

最后一条的 payload 从偏移 7 开始：`uptime_ms=1000`、`frame_seq=42`、
`target_id=3`、`state=1`、`color=1`、`confidence=95`、`flags=1`，
随后 `333, 240, 86, 46, +41, -2`。

## 6. 电控参考实现

[`core/rm_vision_link.h`](../core/rm_vision_link.h) 是可直接 `#include` 的
C99 单头文件：

- 不依赖结构体 `#pragma pack`，逐字节解析小端字段；
- 提供 `rmv_build_set_color` / `rmv_build_ping`、流式 `rmv_parser_push`、
  `rmv_parse_aim`、`rmv_parse_ack`；
- 对未知 flags、非法枚举、非规范无效帧等语义错误返回 `-1`；
- 无动态内存分配，适合 STM32 等裸机/RTOS 电控。

典型接收循环：

```c
rmv_parser_t parser;
rmv_frame_t frame;
rmv_parser_init(&parser);

void uart_rx_byte_isr(uint8_t byte)   /* 或主循环里逐字节喂入 */
{
    int rc = rmv_parser_push(&parser, byte, &frame);
    if (rc == 1) {
        if (frame.type == RMV_MSG_AIM && frame.payload_len == RMV_AIM_PAYLOAD_SIZE) {
            rmv_aim_t aim;
            if (rmv_parse_aim(frame.payload, frame.payload_len, &aim) == 0) {
                on_aim(&aim);
            }
        } else if (frame.type == RMV_MSG_ACK) {
            rmv_ack_t ack;
            if (rmv_parse_ack(frame.payload, frame.payload_len, &ack) == 0) {
                on_ack(frame.seq, &ack);
            }
        }
    }
}
```

发送切换颜色（电控侧）：

```c
uint8_t tx[16];
size_t n = rmv_build_set_color(seq++, RMV_COLOR_BLUE, tx, sizeof(tx));
if (n > 0) { uart_write(tx, n); /* 等待 seq 相同的 ACK */ }
```

主机黄金向量测试在 [`tests/test_link.c`](../tests/test_link.c)：

```bash
python build.py host
```

## 7. 带宽与调整

- `AIM` 线长 35 字节，30 Hz ≈ 1050 B/s；115200 8N1 足够。计算 ACK、噪声后仍很宽裕。
- 若提高分辨率/帧率，`AIM` 长度不变；带宽随发送频率线性增长。超过约 250 Hz 时需重新
  评估 UART 余量，或按实际需要降频发送（但控制安全要求不变）。
- 修改协议字段/单位时，同时修改视觉端 `src/protocol.cpp`、电控头文件、本文件和两边测试，
  并升级 `version`，禁止静默改变旧字段含义。

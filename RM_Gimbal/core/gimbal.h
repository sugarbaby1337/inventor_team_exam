#pragma once
#include "config.h"
#include "protocol.h"

typedef struct {
    int32_t min_md, max_md;
    int zero_us, minus_us, plus_us; /* 零位、负端、正端，可反向 */
    int gain, dead_px, speed_dps;   /* gain 单位为毫度/秒/像素 */
} Axis;
extern const Axis axis[2];
typedef enum { CHECK, CENTER, MANUAL, WAITING, TRACK, HOLD, RETURNING, FAULT } State;
typedef struct {
    State state;
    /* 下标 0 航向，1 俯仰。pos 为限速后的指令，goal 为下一目标，单位均为毫度。 */
    int32_t pos[2], goal[2];
    /* since 为本次阶段计时起点，tick 为上次控制节拍，时间单位均为 ms。
     * last_target 只计自动模式有效目标，last_rx 还计入无目标的新帧。
     * seq 为最近帧号，accepted 和 old 分别统计新帧及重复、倒序帧。 */
    uint32_t since, tick, last_target, last_rx, seq, accepted, old;
    uint8_t color, selected, wait_color;
    uint16_t target_id;
    int16_t dx, dy;                /* 画面中心为原点，向右、向下为正 */
    bool have_seq, have_target, automatic;
} Gimbal;
typedef struct {
    uint32_t ms, mv;
    uint16_t raw;
    uint8_t count;
    bool low, valid;
} Battery;
typedef struct {
    uint8_t candidate, stable;
    uint32_t change, down;
} Buttons;
/* active 表示允许硬件输出，trip 表示故障已锁存。两者与跟踪状态分开。 */
typedef struct { bool active, trip; } OutputGate;

void gate_update(OutputGate *gate, bool requested, bool boot_edge, bool power,
                 bool imu_online, bool released, bool fault);
bool calibration_ok(const Axis *a);
int pulse_us(const Axis *a, int32_t md);
void init_control(Gimbal *g, uint32_t ms);
void command(Gimbal *g, char cmd, uint32_t ms);
void expect_color(Gimbal *g, uint8_t color);
void vision(Gimbal *g, Frame f, uint32_t ms);
/* 主循环每个新节拍调用一次。jog 取 -1、0、+1，来自消抖后的方向键。 */
void step(Gimbal *g, uint32_t ms, int jog);
int keys(Gimbal *g, Buttons *b, uint8_t mask, uint32_t ms);
void sample(Battery *b, uint16_t raw, uint32_t ms);
bool battery_ok(const Battery *b, uint32_t ms);
const char *state_name(State s);

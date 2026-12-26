#include "gimbal.h"

/* 示例标定表。两行依次为航向和俯仰，端点脉宽仅供仿真。
 * 列依次为角度下限/上限、零位/负端/正端脉宽、增益、死区和跟踪限速。
 * 若安装方向相反，按实测重填两端脉宽，保留图像坐标约定。 */
const Axis axis[2] = {
    { -90000, 90000, 1500, 1000, 2000, 240, 4, 60 },
    { -30000, 60000, 1500, 1333, 1833, 220, 4, 50 }
};
_Static_assert(R_BOTTOM_K > 0 && R_TOP_K + R_BOTTOM_K < 200, "divider (kOhm)");
_Static_assert(LOW_MV < CLEAR_MV && ADC_REF_MV <= 3600, "battery config");
_Static_assert(HOME_DPS >= 45 && HOME_DPS <= 90, "return speed");
_Static_assert(FRAME_US > 3000 && FRAME_US <= 65535, "timer period");

/* 只允许从自检进入回中的那个节拍开输出。运行中欠压停机后必须复位。 */
void gate_update(OutputGate *gate, bool requested, bool boot_edge, bool power,
                 bool imu_online, bool released, bool fault)
{
    if (!requested || gate->trip) {
        gate->active = false;
        return;
    }
    if (boot_edge) {
        gate->active = power && imu_online && released && !fault;
        if (!gate->active) gate->trip = true;
    }
    if (fault || (gate->active && !power)) {
        gate->active = false;
        gate->trip = true;
    }
}

static int32_t clamp(int32_t x, int32_t lo, int32_t hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* 这里只检查参数范围和单调性，机械限位及零位仍需在实物上标定。 */
bool calibration_ok(const Axis *a)
{
    if (a->min_md >= 0 || a->min_md < -90000 ||
        a->max_md <= 0 || a->max_md > 90000 ||
        a->minus_us < 500 || a->minus_us > 2500 ||
        a->plus_us < 500 || a->plus_us > 2500 ||
        a->gain < 1 || a->gain > 3000 || a->dead_px < 0 || a->dead_px > 100 ||
        a->speed_dps < 1 || a->speed_dps > 180) return false;
    return (a->minus_us < a->zero_us && a->zero_us < a->plus_us) ||
           (a->minus_us > a->zero_us && a->zero_us > a->plus_us);
}

/* 先限幅再分段线性插值。俯仰下行和上行行程不同，各自使用对应端点。 */
int pulse_us(const Axis *a, int32_t md)
{
    md = clamp(md, a->min_md, a->max_md);
    int end = md < 0 ? a->minus_us : a->plus_us;
    int span = md < 0 ? a->min_md : a->max_md;
    return a->zero_us + (end - a->zero_us) * md / span;
}

const char *state_name(State s)
{
    static const char *const names[] = {
        "CHECK","CENTER","MANUAL","WAIT","TRACK","HOLD","RETURN","FAULT"
    };
    return names[s];
}

void init_control(Gimbal *g, uint32_t ms)
{
    *g = (Gimbal){.state=CHECK, .since=ms, .tick=ms};
    if (!calibration_ok(&axis[0]) || !calibration_ok(&axis[1]) ||
        axis[1].min_md < -30000 || axis[1].max_md > 60000) g->state = FAULT;
}

static void stop_here(Gimbal *g)
{
    for (int i=0; i<2; ++i) g->goal[i] = g->pos[i];
}

static void mode(Gimbal *g, bool automatic, uint32_t ms)
{
    /* 模式变化时取消尚未走完的角度指令，帧号基准保留。 */
    stop_here(g);
    g->automatic = automatic;
    g->have_target = false;
    g->since = ms;
    g->state = automatic ? WAITING : MANUAL;
}

void command(Gimbal *g, char cmd, uint32_t ms)
{
    if (g->state == CHECK || g->state == CENTER || g->state == FAULT) return;
    if (cmd == 'm' || cmd == 'a') {
        if (g->automatic != (cmd == 'a')) mode(g, cmd=='a', ms);
        return;
    }
    if (cmd == 'c') {
        mode(g, false, ms);
        g->goal[0] = g->goal[1] = 0;
        return;
    }
    if (g->automatic) return;
    if (cmd == 'r') g->have_seq = false; /* 仅手动状态允许重建序号基准 */
    if (cmd == 'x') g->selected ^= 1;
    int i = (cmd == 'w' || cmd == 's');
    int dir = (cmd=='w' || cmd=='d') - (cmd=='s' || cmd=='j');
    if (dir) g->goal[i] = clamp(g->goal[i]+dir*STEP_MD,axis[i].min_md,axis[i].max_md);
}

/* 比例控制把像素差换成角速度，再按帧间隔折算为本帧的角度增量。
 * 例如航向偏右 100 px，增益 240 毫度/(秒·像素)，33 ms 得到 +792 毫度。 */
static int32_t correction(const Axis *a, int px, uint32_t dt)
{
    if (px >= -a->dead_px && px <= a->dead_px) return 0;
    int speed = clamp(px * a->gain, -a->speed_dps*1000, a->speed_dps*1000);
    return speed * (int)dt / 1000;
}

/* 只接受所请求颜色的新 AIM。失败时不恢复旧颜色跟踪，仍可手动操作。 */
void expect_color(Gimbal *g, uint8_t color)
{
    g->wait_color = color;
    g->dx = g->dy = 0;
    g->target_id = 0;
    if (g->state == TRACK) {
        stop_here(g);
        g->state = HOLD;
    }
}

void vision(Gimbal *g, Frame f, uint32_t ms)
{
    /* 无符号减法允许序号从 UINT32_MAX 回绕到 0。相隔半圈及以上按旧帧处理。
     * 先判新旧再写时间戳，重放同一帧就无法延长跟踪时间。 */
    uint32_t delta = f.seq - g->seq;
    if (g->have_seq && (!delta || delta >= 0x80000000u)) {
        ++g->old;
        return;
    }
    g->have_seq = true;
    g->seq = f.seq;
    g->last_rx = ms;
    ++g->accepted;
    bool changed = f.color != g->color || f.target_id != g->target_id;
    g->color = f.color;
    if (g->wait_color && f.color != g->wait_color) f.valid = 0;
    else g->wait_color = 0;
    g->target_id = f.valid ? f.target_id : 0;
    g->dx = f.valid ? f.dx : 0;
    g->dy = f.valid ? f.dy : 0;
    /* 手动期间仍记序号，切自动时重发刚才的帧不会生效。 */
    if (!g->automatic || g->state == FAULT) return;
    if (!f.valid) {
        if (g->state == TRACK) {
            stop_here(g);
            g->state = HOLD;
        }
        return; /* 空帧不能推迟判丢 */
    }
    /* 重获或更换目标时用标称 30 fps 的一帧，避免把丢失期间的时间算给新目标。 */
    uint32_t dt = g->state == TRACK && !changed ? ms-g->last_target : 33u;
    if (dt > 80) dt = 80;
    g->last_target = ms;
    g->have_target = true;
    g->state = TRACK;
    /* 图像右、下为正，云台右、上为正。只在新帧上计算一次。 */
    int error[2] = { f.dx, -f.dy };
    for (int i=0; i<2; ++i) {
        int32_t target = g->pos[i] + correction(&axis[i],error[i],dt);
        g->goal[i] = clamp(target, axis[i].min_md, axis[i].max_md);
    }
}

void step(Gimbal *g, uint32_t ms, int jog)
{
    uint32_t dt = ms-g->tick;
    g->tick = ms;
    if (dt > LOOP_CAP_MS) dt = LOOP_CAP_MS; /* 卡顿后禁止一次大跳 */
    if (g->state == FAULT) return;
    if (g->state == CHECK) {
        if (ms-g->since >= CHECK_MS) {
            g->state = CENTER;
            g->since = ms;
        }
        return;
    }
    if (g->state == CENTER) {
        if (ms-g->since >= SETTLE_MS) mode(g,false,ms);
        return;
    }
    if (g->have_seq && ms-g->last_rx >= LOST_MS) {
        g->dx = g->dy = 0;
        g->target_id = 0;
    }
    /* 新空帧可更新 last_rx，却不能刷新 last_target。刚切自动还没有目标时，
     * 从切换时刻起算，避免在偏离零位的位置无限等待。 */
    uint32_t reference = g->have_target ? g->last_target : g->since;
    if (g->automatic && g->state != RETURNING &&
        (g->state != WAITING || g->pos[0] || g->pos[1]) && ms-reference >= LOST_MS) {
        g->state = RETURNING;
        g->goal[0] = g->goal[1] = 0;
        g->have_target = false;
        g->since = ms;
    }
    for (int i=0; i<2; ++i) {
        int speed = g->state == RETURNING ? HOME_DPS :
                    (g->automatic ? axis[i].speed_dps : MANUAL_DPS);
        /* 度/秒 × 毫秒 = 毫度。限制本次位移，剩余距离不足一步时恰好到达。 */
        int limit = speed * (int)dt;
        if (!g->automatic && jog && i==g->selected)
            g->goal[i] = clamp(g->pos[i]+jog*limit,axis[i].min_md,axis[i].max_md);
        g->pos[i] += clamp(g->goal[i]-g->pos[i],-limit,limit);
    }
    if (g->state == RETURNING && !g->pos[0] && !g->pos[1]) {
        g->state = WAITING;
        g->since = ms;
    }
}

/* mask bit0=功能键，bit1=负向，bit2=正向。短按松开切轴，长按松开切模式。 */
int keys(Gimbal *g, Buttons *b, uint8_t mask, uint32_t ms)
{
    if (mask != b->candidate) {
        b->candidate = mask;
        b->change = ms;
    }
    if (mask != b->stable && ms-b->change >= 25) {
        if (mask == 1) b->down = ms;
        if (b->stable == 1 && !mask)
            command(g, ms-b->down >= 800 ? (g->automatic?'m':'a') : 'x', ms);
        b->stable = mask;
    }
    if (mask != b->stable) return 0;
    return (mask == 4) - (mask == 2);
}

void sample(Battery *b, uint16_t raw, uint32_t ms)
{
    b->raw = raw;
    if (!raw || raw >= 4095) {
        b->valid = false;
        b->count = 0;
        return;
    }
    /* 12 位 ADC 先折算 PA1 电压，再还原分压前电压。分子加半个分母做四舍五入。 */
    uint32_t mv = (raw*ADC_REF_MV*(R_TOP_K+R_BOTTOM_K)+4095u*R_BOTTOM_K/2) /
                  (4095u*R_BOTTOM_K);
    /* 首次采样直接赋值，之后保留 3/4 旧值。连续四次有效才允许使用电压。 */
    b->mv = b->count ? (3*b->mv+mv+2)/4 : mv;
    if (b->count < 4) ++b->count;
    b->valid = b->count >= 4;
    b->ms = ms;
    if (b->mv <= LOW_MV) b->low = true;
    else if (b->mv >= CLEAR_MV) b->low = false;
}

bool battery_ok(const Battery *b, uint32_t ms)
{
    return b->valid && !b->low && ms-b->ms <= ADC_STALE_MS && b->mv <= 8600;
}

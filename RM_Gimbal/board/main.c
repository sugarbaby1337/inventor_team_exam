#include "io.h"
#include <stdio.h>
#include <string.h>

/* 中断只搬运串口数据，解析和控制都在主循环中进行。
 * 用调试器观察 control（状态和角度）、parser（协议统计）及 gate（硬件输出许可）。 */
Gimbal control;
Parser parser;
static Buttons buttons;
static OutputGate gate;
static uint32_t stale, v_errors, d_errors;
static char line[448];

static void receive(void)
{
    uint8_t byte;
    uint32_t when;
    Frame f;
    /* 每轮限制处理量，即使不停发噪声也要回来处理控制任务。 */
    for (int k=0; k<64 && pop(&camera,&byte,&when); ++k) {
        uint32_t n = camera.errors + camera.overflow;
        /* 错误或积压会使拼出来的包不再可信。清掉半包和积压字节，
         * 保留最后的有效目标时间，让控制层按原期限回中。 */
        if (v_errors != n || HAL_GetTick()-when > QUEUE_AGE_MS) {
            v_errors = n;
            ++stale;
            parser.n = 0;
            discard(&camera);
            break;
        }
        /* 使用最后一个字节的到达时间，避免排队让旧数据看起来像刚收到。 */
        if (parse_byte(&parser,byte,when,&f)) vision(&control,f,when);
    }
    if (!PRODUCT) return;
    for (int k=0; k<8 && pop(&debug,&byte,&when); ++k) {
        uint32_t n = debug.errors + debug.overflow;
        if (d_errors != n || HAL_GetTick()-when > QUEUE_AGE_MS) {
            d_errors = n;
            discard(&debug);
            break;
        }
        /* 模式或序号基准改变时丢弃视觉口缓存，避免使用切换前累积的数据。 */
        if (byte=='a' || byte=='m' || byte=='r' || byte=='c') {
            parser.n = 0;
            discard(&camera);
        }
        if (request_cmd(&parser,(char)byte)) {
            if (parser.type==RMV_MSG_SET_COLOR) {
                parser.n=0;
                discard(&camera);
                expect_color(&control,parser.wanted);
            }
        } else command(&control,(char)byte,when);
    }
}

/* 每 200 ms 抽样。md 记录软件角度命令，out 表示 PWM 是否获准输出。 */
static void report(uint32_t now)
{
    int n = snprintf(line,sizeof line,
        "AL1 t=%lu state=%s out=%d trip=%d axis=%d md=%ld,%ld seq=%lu color=%u tid=%u px=%d,%d want=%u ack=%s cmd=%u tries=%u ok=%lu old=%lu bad=%lu gap=%lu drop=%lu err=%lu,%lu",
        (unsigned long)now,state_name(control.state),gate.active,gate.trip,control.selected,
        (long)control.pos[0],(long)control.pos[1],(unsigned long)control.seq,
        (unsigned)control.color,(unsigned)control.target_id,control.dx,control.dy,
        (unsigned)control.wait_color,reply_name(parser.reply),(unsigned)parser.cmd_seq,
        (unsigned)parser.attempts,(unsigned long)control.accepted,(unsigned long)control.old,
        (unsigned long)parser.bad,(unsigned long)parser.gaps,(unsigned long)stale,
        (unsigned long)(camera.errors+camera.overflow),(unsigned long)(debug.errors+debug.overflow));
    if (n < 0 || (unsigned)n >= sizeof line) return;
    if (PRODUCT)
        snprintf(line+n,sizeof line-(unsigned)n,
            " adc=%u mv=%lu bat=%d low=%d imu=%d id=%02X i2cerr=%lu acc=%d,%d,%d gyro=%d,%d,%d\r\n",
            (unsigned)battery.raw,(unsigned long)battery.mv,battery_ok(&battery,now),
            battery.low,imu.online,(unsigned)imu.id,(unsigned long)imu.errors,
            imu.ax,imu.ay,imu.az,imu.gx,imu.gy,imu.gz);
    else snprintf(line+n,sizeof line-(unsigned)n," SIM\r\n");
    /* 成品 USART2 只收发 ArmorLink，文本留给 USART1。 */
    transmit(PRODUCT ? &debug : &camera,line,strlen(line));
}

int main(void)
{
    peripherals();
    sensors_init();
    init_control(&control,HAL_GetTick());
    uint32_t log_ms = HAL_GetTick();
    for (;;) {
        /* 每轮都取串口字节。同一毫秒内只做一次控制计算，避免循环快慢影响速度。 */
        receive();
        uint32_t now = HAL_GetTick();
        if (now == control.tick) continue;
        if (PRODUCT && !camera.length) {
            uint8_t command_bytes[CMD_CAP];
            size_t n=next_tx(&parser,now,command_bytes);
            if (n) transmit(&camera,command_bytes,n);
        }
        sensors(now);
        bool before = control.automatic;
        int jog = keys(&control,&buttons,read_buttons(),now);
        if (before != control.automatic) {
            discard(&camera);
            parser.n = 0;
        }
        State last = control.state;
        step(&control,now,jog);
        /* 学习板只做虚拟跟踪。成品只允许在自检结束时启动一次。 */
        if (!PRODUCT && last==CENTER && control.state==MANUAL) command(&control,'a',now);
        bool power = battery_ok(&battery,now);
        bool running = gate.active;
        gate_update(&gate, PRODUCT && (ENABLE_AXES || CH3_SCOPE_ONLY),
                    last==CHECK && control.state==CENTER, power,
                    imu.online, read_buttons()==0, control.state==FAULT);
        /* 状态改变时才启停定时器。运行中只改比较值，避免反复启动打断脉冲。 */
        if (!running && gate.active && !pwm_begin()) {
            gate.active = false;
            gate.trip = true;
        }
        if (running && !gate.active) pwm_off();
        if (gate.trip) control.state = FAULT;
        if (gate.active) pwm_update(&control);
        indicators(!power,control.automatic,imu.online);
        if (now-log_ms >= 200) {
            log_ms = now;
            report(now);
        }
    }
}

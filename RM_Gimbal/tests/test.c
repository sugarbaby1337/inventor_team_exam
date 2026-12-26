#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gimbal.h"

static Frame target(uint32_t n) { return (Frame){n,1,1,100,60,1}; }
/* 把 t 作为刚完成回中的时刻。使用无符号时间，t 很小时也能模拟计时器回绕。 */
static Gimbal ready(uint32_t t)
{
    Gimbal g;
    init_control(&g,t-CHECK_MS-SETTLE_MS);
    assert(g.state==CHECK);
    command(&g,'a',t-SETTLE_MS);
    step(&g,t-SETTLE_MS,0);
    assert(g.state==CENTER && !g.automatic);
    step(&g,t,0);
    assert(g.state==MANUAL && !g.pos[0] && !g.pos[1]);
    return g;
}
static const uint8_t golden[PACKET] = {
    0xa5,0x5a,1,1,42,0,26,0xe8,3,0,0,42,0,0,0,3,0,1,1,95,1,0x4d,1,0xf0,0,
    86,0,46,0,41,0,0xfe,0xff,0x7d,0x38
};

/* 修改协议字段后重算 CRC，使测试能到达字段校验分支。 */
static void reseal(uint8_t *b)
{
    rmv_put_u16le(b+33,rmv_crc16_ccitt_false(b+2,31));
}

static int feed(Parser *p, uint8_t *buf, int n, uint32_t t, Frame *f)
{
    int count=0;
    for (int i=0;i<n;i++) count+=parse_byte(p,buf[i],t,f);
    return count;
}

static void gate_test(void)
{
    OutputGate o={0};
    gate_update(&o,false,true,true,true,true,false);
    assert(!o.active && !o.trip);
    gate_update(&o,true,false,true,true,true,false);
    assert(!o.active);
    for (int i=0;i<4;i++) {
        OutputGate blocked={0};
        gate_update(&blocked,true,true,i!=0,i!=1,i!=2,i==3);
        assert(!blocked.active && blocked.trip);
    }
    gate_update(&o,true,true,true,true,true,false);
    assert(o.active && !o.trip);
    gate_update(&o,true,false,true,false,false,false);
    assert(o.active);
    gate_update(&o,true,false,false,true,true,false);
    assert(!o.active && o.trip);
    gate_update(&o,true,true,true,true,true,false);
    assert(!o.active && o.trip);
    puts("PASS output gate: locked, boot conditions, power fault latch, no restart");
}

/* 以模拟时间运行 600000 个节拍，每 10 秒中有 3 秒断流，逐步检查角度和速度。 */
static void soak(void)
{
    Gimbal g=ready(0);
    command(&g,'a',0);
    for (uint32_t t=1;t<=600000;t++) {
        if (!(t%40) && t%10000<7000) {
            Frame f={t,1,1,t%16000<8000?319:-320,t%12000<6000?239:-240,1};
            vision(&g,f,t);
        }
        int32_t a=g.pos[0], b=g.pos[1];
        step(&g,t,0);
        assert(g.pos[0]>=-90000 && g.pos[0]<=90000 && g.pos[1]>=-30000 && g.pos[1]<=60000);
        assert(abs((int)(a-g.pos[0]))<=60 && abs((int)(b-g.pos[1]))<=55);
        if (t%10000==9999) assert(!g.pos[0] && !g.pos[1]);
    }
    puts("PASS simulated 600000 ticks: limits, slew, loss and reacquisition");
}

static void wire(void)
{
    Parser p={.n=0};
    uint8_t b[PACKET*2];
    Frame f={0};
    memcpy(b,golden,PACKET);
    memcpy(b+PACKET,golden,PACKET);
    assert(!feed(&p,b,7,5,&f));
    assert(feed(&p,b+7,PACKET-7,8,&f)==1 && f.seq==42 && f.dx==13 && f.dy==0);
    assert(f.target_id==3 && f.valid && f.color==1);
    assert(feed(&p,b,sizeof b,10,&f)==2);
    for (int bit=0;bit<8*PACKET;bit++) {
        b[bit/8]^=1<<(bit%8);
        assert(feed(&p,b,sizeof b,11,&f)==1);
        b[bit/8]^=1<<(bit%8);
    }
    assert(!feed(&p,b,6,12,&f) && !feed(&p,b+6,PACKET-6,99,&f) && p.gaps);
    assert(!feed(&p,b,11,100,&f) && feed(&p,b,PACKET,101,&f)==1);
    for (int i=1;i<PACKET;i++) {
        assert(!feed(&p,b,i,103,&f));
        assert(feed(&p,b,PACKET,104,&f)==1);
    }
    const uint8_t corrupt[][2]={{4,1},{17,2},{20,0},{20,3},{19,101},{18,3},{30,4},{15,0}};
    for (unsigned i=0;i<sizeof corrupt/sizeof *corrupt;i++) {
        memcpy(b,golden,PACKET);
        b[corrupt[i][0]]=corrupt[i][1];
        reseal(b);
        assert(!feed(&p,b,PACKET,111,&f));
    }
    memcpy(b,golden,PACKET);
    rmv_put_u16le(b+29,375);
    rmv_put_u16le(b+31,250);
    reseal(b);
    assert(feed(&p,b,PACKET,120,&f)==1 && f.dx==120 && f.dy==60);
    rmv_put_u16le(b+29,(uint16_t)-1000);
    rmv_put_u16le(b+31,1000);
    reseal(b);
    assert(feed(&p,b,PACKET,121,&f)==1 && f.dx==-320 && f.dy==240);
    puts("PASS ArmorLink AIM: reference, split, joins, 280 bit flips, recovery, ranges, semantics");
}

static void commands(void)
{
    Parser p={.n=0};
    uint8_t tx[CMD_CAP];
    uint8_t ack[]={0xa5,0x5a,1,0x80,1,0,2,0x10,0,0xcd,0x5a};
    uint8_t blue[]={0xa5,0x5a,1,0x10,1,0,1,2,0x2d,0x2a};
    Frame f={0};
    assert(request_cmd(&p,'B') && p.wanted==2 && !request_cmd(&p,'R'));
    assert(next_tx(&p,0,tx)==sizeof blue && !memcmp(tx,blue,sizeof blue));
    assert(!next_tx(&p,49,tx) && next_tx(&p,50,tx)==10);
    assert(!feed(&p,ack,sizeof ack,55,&f) && p.reply==ACK_OK);
    assert(!next_tx(&p,110,tx));
    assert(request_cmd(&p,'P'));
    assert(next_tx(&p,120,tx)==9 && tx[3]==RMV_MSG_PING);
    assert(!feed(&p,ack,sizeof ack,121,&f) && p.reply==PENDING && p.ignored_ack==1);
    for (int i=1;i<=3;i++) assert(next_tx(&p,120+50*i,tx)==9);
    assert(!next_tx(&p,320,tx) && p.reply==TIMED_OUT);
    Gimbal g=ready(0);
    command(&g,'a',0);
    vision(&g,target(1),10);
    expect_color(&g,2);
    vision(&g,target(2),20);
    assert(g.state==HOLD && g.goal[0]==g.pos[0] && g.last_target==10);
    vision(&g,(Frame){3,1,2,100,60,7},30);
    assert(g.state==TRACK && g.target_id==7 && !g.wait_color);
    vision(&g,(Frame){4,1,2,100,60,8},40);
    assert(g.target_id==8 && g.goal[0]==792);
    step(&g,189,0);
    assert(g.state==TRACK);
    step(&g,190,0);
    assert(g.state!=TRACK && !g.target_id && !g.dx && !g.dy);
    puts("PASS ACK match/retry/timeout, color guard, target switch, 150 ms stale");
}

static void manual(void)
{
    Gimbal g=ready(0);
    Buttons b={0};
    keys(&g,&b,1,1); keys(&g,&b,0,5); keys(&g,&b,0,32);
    assert(!g.selected);
    keys(&g,&b,1,40); keys(&g,&b,1,65); keys(&g,&b,0,100); keys(&g,&b,0,126);
    assert(g.selected==1);
    keys(&g,&b,4,127);
    assert(keys(&g,&b,4,155)==1 && !keys(&g,&b,6,156));
    for (int i=1;i<=5000;i++) step(&g,i,1);
    assert(g.pos[1]==60000);
    for (int i=5001;i<=10000;i++) step(&g,i,-1);
    assert(g.pos[1]==-30000);
    for (int i=0;i<70;i++) command(&g,'j',10001);
    step(&g,12000,0);
    assert(g.pos[0]==-MANUAL_DPS*(int)LOOP_CAP_MS && g.goal[0]==-90000);
    vision(&g,target(41),12000);
    keys(&g,&b,1,12001); keys(&g,&b,1,12030); keys(&g,&b,0,12900); keys(&g,&b,0,12930);
    assert(g.automatic && g.goal[0]==g.pos[0]);
    vision(&g,target(41),12931);
    assert(g.state==WAITING && g.old==1);
    step(&g,13200,0);
    assert(g.state==RETURNING);
    command(&g,'m',13201);
    command(&g,'c',13202);
    assert(!g.automatic && !g.goal[1]);
    puts("PASS boot/manual: debounce, switch, jog, limits, stalled loop, center");
}

static void tracking(void)
{
    Gimbal g=ready(0);
    command(&g,'a',0);
    vision(&g,target(0xffffffffu),1);
    int goal=g.goal[0];
    assert(goal==792 && g.goal[1]<0);
    for (int i=2;i<=100;i++) step(&g,i,0);
    assert(g.pos[0]==goal && g.goal[0]==goal);
    vision(&g,(Frame){0,1,2,4,-4,2},101);
    assert(g.goal[0]==g.pos[0] && g.goal[1]==g.pos[1] && g.color==2);
    vision(&g,target(0),150);
    vision(&g,target(0xffffffffu),200);
    assert(g.old==2 && g.last_target==101 && g.last_rx==101);
    vision(&g,(Frame){1,0,2,0,0,0},210);
    assert(g.state==HOLD && g.last_rx==210 && g.last_target==101);
    vision(&g,target(2),230);
    assert(g.state==TRACK);
    command(&g,'m',240); command(&g,'r',241); command(&g,'a',242);
    vision(&g,target(0),243);
    assert(g.state==TRACK && !g.seq);
    puts("PASS tracking: signs, deadband, once per frame, color, wrap, replay, restart");
}

/* 从两个正限位开始，分别模拟断流、重帧、持续空帧和倒序帧。
 * 统计的是两轴指令归零时间，真实负载的稳定时间要在台架上另测。 */
static void loss(int type)
{
    uint32_t start=UINT32_MAX-100;
    Gimbal g=ready(start);
    command(&g,'a',start);
    g.pos[0]=90000; g.pos[1]=60000;
    vision(&g,(Frame){10,1,1,0,0,1},start);
    int duration=0;
    for (unsigned i=1;i<=3000;++i) {
        uint32_t now=start+i;
        if (!(i%20)) {
            if (type==1) vision(&g,target(10),now);
            if (type==2) vision(&g,(Frame){10+i,0,1,0,0,0},now);
            if (type==3) vision(&g,target(9),now);
        }
        int prev=g.pos[0];
        step(&g,now,0);
        if (i<LOST_MS) assert(g.pos[0]==90000);
        if (i==LOST_MS) assert(g.state==RETURNING);
        assert(g.pos[0]<=prev && prev-g.pos[0]<=HOME_DPS && g.pos[0]>=0 && g.pos[1]>=0);
        if (!duration && !g.pos[0] && !g.pos[1]) duration=(int)i;
    }
    assert(duration>0 && duration<2300 && g.state==WAITING);
    printf("PASS loss %-10s t=%d ms (command only, 1 ms ticks)\n",
           ((const char*[]){"silence","duplicate","invalid","older"})[type],duration);
}

static void analog(void)
{
    Axis a=axis[0];
    assert(pulse_us(&a,-99999)==1000 && pulse_us(&axis[1],0)==1500);
    a.plus_us=1000; a.minus_us=2000;
    assert(calibration_ok(&a) && pulse_us(&a,45000)==1250);
    a.zero_us=1000;
    assert(!calibration_ok(&a));
    Battery b={0};
    for (int i=0;i<4;i++) sample(&b,3102,i);
    assert(battery_ok(&b,3) && abs((int)b.mv-7500)<3 && !battery_ok(&b,400));
    for (int i=0;i<20;i++) sample(&b,2750,500+i);
    assert(b.low);
    for (int i=0;i<20;i++) sample(&b,2850,600+i);
    assert(b.low);
    for (int i=0;i<20;i++) sample(&b,3102,700+i);
    assert(!b.low);
    sample(&b,4095,800);
    assert(!battery_ok(&b,800));
    puts("PASS servo/ADC: mapping, inversion, divider, filtering, hysteresis, stale, saturation");
}

/* 输入为时间戳加十六进制帧。单独的时间戳表示这一刻没有串口字节。 */
static int replay(void)
{
    char line[256], hex[2*PACKET+1];
    Parser p={.n=0};
    Gimbal g=ready(0);
    command(&g,'a',0);
    unsigned prev=0,t=0;
    puts("ms,state,yaw_md,pitch_md,seq,accepted,old,bad");
    while (fgets(line,sizeof line,stdin)) {
        int fields=sscanf(line,"%u %70s",&t,hex);
        if (fields<1 || t<prev || t>3600000) return 2;
        while (prev<t) step(&g,++prev,0);
        if (fields==2) {
            if (strlen(hex)!=2*PACKET) return 3;
            for (unsigned k=0;k<PACKET;k++) {
                unsigned x;
                Frame f;
                if (sscanf(hex+2*k,"%2x",&x)!=1) return 4;
                if (parse_byte(&p,(uint8_t)x,t,&f)) vision(&g,f,t);
            }
        }
        printf("%u,%s,%d,%d,%u,%u,%u,%u\n",t,state_name(g.state),(int)g.pos[0],
               (int)g.pos[1],(unsigned)g.seq,(unsigned)g.accepted,(unsigned)g.old,(unsigned)p.bad);
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc==2 && !strcmp(argv[1],"--replay")) return replay();
    wire(); commands(); manual(); tracking(); analog(); gate_test(); soak();
    for (int i=0;i<4;i++) loss(i);
    puts("All C tests passed.");
    return 0;
}

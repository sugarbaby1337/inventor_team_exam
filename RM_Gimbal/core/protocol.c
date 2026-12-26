#include "protocol.h"
#include "config.h"

_Static_assert(PACKET == 35, "ArmorLink v1 AIM length");

/* 以标称 640x480 为基准，保留原有 px 增益。负数与正数对称舍入。 */
static int16_t pixels(int16_t per_mille, int span)
{
    int32_t scaled = (int32_t)per_mille * span;
    return (int16_t)((scaled + (scaled < 0 ? -1000 : 1000)) / 2000);
}

static bool decode_aim(const uint8_t *b, Frame *out)
{
    /* b[6] 是负载长度，b+7 指向负载。外层序号应与 32 位帧号低 16 位一致。 */
    rmv_aim_t a;
    if (rmv_parse_aim(b+7,b[6],&a) != 0 ||
        (uint16_t)a.frame_seq != rmv_get_u16le(b+4)) return false;
    *out = (Frame){a.frame_seq, a.valid, a.color,
                   pixels(a.error_x,IMAGE_W), pixels(a.error_y,IMAGE_H),a.target_id};
    return true;
}

static bool decode_ack(Parser *p, const uint8_t *b)
{
    rmv_ack_t ack;
    if (rmv_parse_ack(b+7,b[6],&ack)!=0) return false;
    /* 延迟到达的 ACK 不能确认另一条命令，必须同时匹配序号和类型。 */
    if (p->reply==PENDING && p->attempts && p->cmd_seq==rmv_get_u16le(b+4)
        && p->type==ack.acked_type) {
        p->reply = ack.result==RMV_ACK_OK ? ACK_OK : REJECTED;
    } else ++p->ignored_ack;
    return true;
}

/* 只接收上位机发来的 AIM、ACK。固定类型提前核长度，坏长度不能拖住下一帧。
 * CRC 和 payload 解析直接调用视觉组的 C99 头文件。ACK 不会刷新目标时限。 */
bool parse_byte(Parser *p, uint8_t byte, uint32_t ms, Frame *out)
{
    if (p->n && ms - p->last > FRAME_GAP_MS) {
        p->n = 0;
        ++p->gaps;
    }
    p->last = ms;
    uint8_t *b=p->bytes;
    b[p->n++] = byte;
    while (p->n) {
        if (b[0]!=RMV_SOF_0) goto skip;
        if (p->n<2) return false;
        if (b[1]!=RMV_SOF_1) goto skip;
        if (p->n<4) return false;
        if (b[2]!=RMV_VERSION || (b[3]!=RMV_MSG_AIM && b[3]!=RMV_MSG_ACK)) goto skip;
        if (p->n<RMV_HEADER_SIZE) return false;
        bool aim = b[3]==RMV_MSG_AIM;
        if (b[6]!=(aim ? RMV_AIM_PAYLOAD_SIZE : 2u)) goto skip;
        unsigned size = RMV_FRAME_OVERHEAD + b[6];
        if (p->n<size) return false;
        /* CRC 跳过两个同步字节，校验范围也不包括末尾的两个 CRC 字节。 */
        if (rmv_crc16_ccitt_false(b+2,size-4)!=rmv_get_u16le(b+size-2)) goto skip;
        bool ok=aim ? decode_aim(b,out) : decode_ack(p,b);
        if (!ok) ++p->bad;
        p->n -= (uint8_t)size;
        if (p->n) memmove(b,b+size,p->n);
        if (aim && ok) return true;
        continue;
    skip:
        /* 候选包错误时只滑过一个字节，保留已经收到的下一个包头。 */
        if (b[0]==RMV_SOF_0) ++p->bad;
        --p->n;
        memmove(b,b+1,p->n);
    }
    return false;
}

bool request_cmd(Parser *p, char c)
{
    if (p->reply==PENDING || (c!='P' && c!='R' && c!='B')) return false;
    ++p->cmd_seq;
    p->type = c=='P' ? RMV_MSG_PING : RMV_MSG_SET_COLOR;
    p->wanted = c=='P' ? 0 : (c=='R' ? RMV_COLOR_RED : RMV_COLOR_BLUE);
    p->attempts=0;
    p->reply=PENDING;
    return true;
}

size_t next_tx(Parser *p, uint32_t ms, uint8_t buf[CMD_CAP])
{
    /* 首发加三次重试，沿用同一命令序号。等待期间不阻塞主循环。 */
    if (p->reply!=PENDING || (p->attempts && ms-p->sent_ms<50u)) return 0;
    if (p->attempts>=4) {
        p->reply=TIMED_OUT;
        return 0;
    }
    ++p->attempts;
    p->sent_ms=ms;
    if (p->type==RMV_MSG_PING) return rmv_build_ping(p->cmd_seq,buf,CMD_CAP);
    return rmv_build_set_color(p->cmd_seq,p->wanted,buf,CMD_CAP);
}

const char *reply_name(Reply r)
{
    static const char *const names[]={"IDLE","PENDING","OK","REJECT","TIMEOUT"};
    return names[r];
}

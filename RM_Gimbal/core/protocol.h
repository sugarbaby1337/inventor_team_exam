#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "rm_vision_link.h"

/* 接收缓冲能容纳最大的 AIM 包，发送缓冲能容纳 SET_COLOR 命令。 */
enum { PACKET = RMV_FRAME_OVERHEAD + RMV_AIM_PAYLOAD_SIZE, CMD_CAP = 10 };
typedef struct {
    uint32_t seq;
    uint8_t valid, color;
    int16_t dx, dy; /* 传给控制层的等效像素 */
    uint16_t target_id;
} Frame;
typedef enum { IDLE, PENDING, ACK_OK, REJECTED, TIMED_OUT } Reply;
typedef struct {
    uint8_t bytes[PACKET], n;
    uint32_t last, bad, gaps;  /* 上一字节到达时刻、坏包计数、半包超时计数 */
    uint16_t cmd_seq;
    uint8_t type, attempts, wanted;
    uint32_t sent_ms, ignored_ack;
    Reply reply;
} Parser;

/* 逐字节输入。仅成功解出一帧 AIM 才返回 true 并写 out，空目标也是合法 AIM。
 * ACK 在解析器内更新 reply，帧号是否重复交给 vision() 判断。 */
bool parse_byte(Parser *p, uint8_t byte, uint32_t ms, Frame *out);
bool request_cmd(Parser *p, char command);
/* 返回本轮应发送的字节数。返回 0 时主循环继续做其他工作。 */
size_t next_tx(Parser *p, uint32_t ms, uint8_t buf[CMD_CAP]);
const char *reply_name(Reply r);

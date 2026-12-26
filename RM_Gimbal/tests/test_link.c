/*
 * Host-side golden-vector test for rm_vision_link.h.
 * Build: cc -std=c99 -Wall -Wextra -Werror firmware/test_link.c -o test_link
 */
#include <stdio.h>
#include <string.h>

#include "rm_vision_link.h"

static int failures = 0;

#define CHECK(condition)                                                           \
    do {                                                                           \
        if (!(condition)) {                                                        \
            fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition);          \
            ++failures;                                                            \
        }                                                                          \
    } while (0)

static void print_hex(const uint8_t *data, size_t len) {
    size_t i;
    for (i = 0; i < len; ++i) {
        printf("%02X%s", data[i], i + 1u == len ? "" : " ");
    }
    putchar('\n');
}

int main(void) {
    static const uint8_t aim_golden[] = {
        0xA5, 0x5A, 0x01, 0x01, 0x2A, 0x00, 0x1A, 0xE8, 0x03, 0x00, 0x00, 0x2A,
        0x00, 0x00, 0x00, 0x03, 0x00, 0x01, 0x01, 0x5F, 0x01, 0x4D, 0x01, 0xF0,
        0x00, 0x56, 0x00, 0x2E, 0x00, 0x29, 0x00, 0xFE, 0xFF, 0x7D, 0x38};
    static const uint8_t set_blue_golden[] = {
        0xA5, 0x5A, 0x01, 0x10, 0x01, 0x00, 0x01, 0x02, 0x2D, 0x2A};
    static const uint8_t ping_golden[] = {
        0xA5, 0x5A, 0x01, 0x11, 0x34, 0x12, 0x00, 0x3A, 0xAA};
    static const uint8_t ack_golden[] = {
        0xA5, 0x5A, 0x01, 0x80, 0x01, 0x00, 0x02, 0x10, 0x00, 0xCD, 0x5A};

    uint8_t buffer[96];
    size_t n;
    rmv_aim_t aim;
    rmv_frame_t frame;
    rmv_ack_t ack;
    rmv_parser_t parser;
    size_t i;

    CHECK(rmv_crc16_ccitt_false((const uint8_t *)"123456789", 9u) == 0x29B1u);

    n = rmv_build_set_color(1u, RMV_COLOR_BLUE, buffer, sizeof(buffer));
    CHECK(n == sizeof(set_blue_golden));
    CHECK(memcmp(buffer, set_blue_golden, sizeof(set_blue_golden)) == 0);
    if (n != sizeof(set_blue_golden) || memcmp(buffer, set_blue_golden, sizeof(set_blue_golden)) != 0) {
        print_hex(buffer, n);
    }

    n = rmv_build_ping(0x1234u, buffer, sizeof(buffer));
    CHECK(n == sizeof(ping_golden));
    CHECK(memcmp(buffer, ping_golden, sizeof(ping_golden)) == 0);

    n = rmv_build_frame(RMV_MSG_ACK, 1u, ack_golden + 7u, 2u, buffer, sizeof(buffer));
    CHECK(n == sizeof(ack_golden));
    CHECK(memcmp(buffer, ack_golden, sizeof(ack_golden)) == 0);

    /* Parse the golden AIM wire frame byte-by-byte. */
    rmv_parser_init(&parser);
    {
        int result = 0;
        for (i = 0; i < sizeof(aim_golden); ++i) {
            result = rmv_parser_push(&parser, aim_golden[i], &frame);
            if (i + 1u < sizeof(aim_golden)) {
                CHECK(result == 0);
            }
        }
        CHECK(result == 1);
    }
    CHECK(parser.len == 0u);
    CHECK(frame.type == RMV_MSG_AIM);
    CHECK(frame.seq == 42u);
    CHECK(frame.payload_len == RMV_AIM_PAYLOAD_SIZE);
    CHECK(rmv_parse_aim(frame.payload, frame.payload_len, &aim) == 0);
    CHECK(aim.uptime_ms == 1000u);
    CHECK(aim.frame_seq == 42u);
    CHECK(aim.target_id == 3u);
    CHECK(aim.state == RMV_STATE_TRACKING);
    CHECK(aim.color == RMV_COLOR_RED);
    CHECK(aim.confidence == 95u);
    CHECK(aim.valid == 1u);
    CHECK(aim.center_x == 333u && aim.center_y == 240u);
    CHECK(aim.width == 86u && aim.height == 46u);
    CHECK(aim.error_x == 41 && aim.error_y == -2);

    /* Garbage, a corrupt frame, then a valid SET_COLOR must resynchronise. */
    {
        uint8_t bad[sizeof(set_blue_golden)];
        int result = 0;
        memcpy(bad, set_blue_golden, sizeof(bad));
        bad[7] ^= 0x01u;
        rmv_parser_init(&parser);
        CHECK(rmv_parser_push(&parser, 0x00u, &frame) == -1);
        CHECK(rmv_parser_push(&parser, 0xA5u, &frame) == 0);
        for (i = 0; i < sizeof(bad); ++i) {
            result = rmv_parser_push(&parser, bad[i], &frame);
        }
        /* Search and CRC failure are reported as -1 once the bad frame ends. */
        CHECK(result == -1);
        result = 0;
        for (i = 0; i < sizeof(ping_golden); ++i) {
            result = rmv_parser_push(&parser, ping_golden[i], &frame);
        }
        CHECK(result == 1);
        CHECK(frame.type == RMV_MSG_PING && frame.seq == 0x1234u);
    }

    /* ACK decode. */
    CHECK(rmv_parse_ack(ack_golden + 7u, 2u, &ack) == 0);
    CHECK(ack.acked_type == RMV_MSG_SET_COLOR && ack.result == RMV_ACK_OK);
    CHECK(rmv_parse_ack(ack_golden + 7u, 1u, &ack) == -1);

    /* Structurally valid payload, but semantically broken frames are rejected. */
    {
        uint8_t payload[RMV_AIM_PAYLOAD_SIZE];
        memcpy(payload, aim_golden + 7u, sizeof(payload));
        payload[13] = 0x03u; /* unknown flag bit */
        CHECK(rmv_parse_aim(payload, RMV_AIM_PAYLOAD_SIZE, &aim) == -1);
        memcpy(payload, aim_golden + 7u, sizeof(payload));
        payload[11] = 0x00u; /* invalid colour */
        CHECK(rmv_parse_aim(payload, RMV_AIM_PAYLOAD_SIZE, &aim) == -1);
        memcpy(payload, aim_golden + 7u, sizeof(payload));
        payload[13] = 0x00u; /* invalid frame with non-zero error */
        CHECK(rmv_parse_aim(payload, RMV_AIM_PAYLOAD_SIZE, &aim) == -1);
    }

    /* Buffer boundaries must not overflow. */
    CHECK(rmv_build_ping(1u, buffer, 8u) == 0u);
    CHECK(rmv_build_set_color(1u, 0u, buffer, sizeof(buffer)) == 0u);
    CHECK(rmv_build_frame(RMV_MSG_AIM, 1u, buffer, RMV_MAX_PAYLOAD + 1u, buffer, sizeof(buffer)) == 0u);

    if (failures != 0) {
        fprintf(stderr, "%d C reference checks failed\n", failures);
        return 1;
    }
    puts("rm_vision_link.h: all golden-vector and parser checks passed");
    return 0;
}

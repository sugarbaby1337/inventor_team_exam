/*
 * rm_vision_link.h - portable C99 reference for the Raspberry Pi vision UART.
 *
 * Vision -> MCU: A5 5A 01 AIM ...    (0x01, 26-byte payload)
 * MCU -> Vision: SET_COLOR (0x10), PING (0x11)
 * Vision -> MCU: ACK (0x80)
 *
 * This is header-only, has no dynamic allocation, and does not depend on
 * struct packing or the host's endianness. All multi-byte fields are LE.
 * See docs/PROTOCOL.md for the field table and MCU safety rules.
 */
#ifndef RM_VISION_LINK_H
#define RM_VISION_LINK_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RMV_SOF_0 0xA5u
#define RMV_SOF_1 0x5Au
#define RMV_VERSION 1u
#define RMV_HEADER_SIZE 7u
#define RMV_FRAME_OVERHEAD 9u
#define RMV_MAX_PAYLOAD 64u
#define RMV_AIM_PAYLOAD_SIZE 26u
#define RMV_PARSER_BUFFER_SIZE 128u

#define RMV_MSG_AIM 0x01u
#define RMV_MSG_SET_COLOR 0x10u
#define RMV_MSG_PING 0x11u
#define RMV_MSG_ACK 0x80u

#define RMV_COLOR_RED 1u
#define RMV_COLOR_BLUE 2u

#define RMV_STATE_SEARCHING 0u
#define RMV_STATE_TRACKING 1u
#define RMV_STATE_LOST 2u

#define RMV_ACK_OK 0u
#define RMV_ACK_BAD_ARGUMENT 1u
#define RMV_ACK_UNSUPPORTED 2u

typedef struct {
    uint32_t uptime_ms;
    uint32_t frame_seq;
    uint16_t target_id;
    uint8_t state;
    uint8_t color;
    uint8_t confidence; /* 0..100 */
    uint8_t valid;      /* 1 only if this frame contained the target */
    uint16_t center_x;
    uint16_t center_y;
    uint16_t width;
    uint16_t height;
    int16_t error_x;    /* [-1000, 1000] per-mille of half frame width */
    int16_t error_y;    /* [-1000, 1000] per-mille of half frame height */
} rmv_aim_t;

typedef struct {
    uint8_t type;
    uint16_t seq;
    uint8_t payload_len;
    uint8_t payload[RMV_MAX_PAYLOAD];
} rmv_frame_t;

typedef struct {
    uint8_t acked_type;
    uint8_t result;
} rmv_ack_t;

typedef struct {
    uint8_t buffer[RMV_PARSER_BUFFER_SIZE];
    uint16_t len;
} rmv_parser_t;

static inline uint16_t rmv_get_u16le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t rmv_get_u32le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void rmv_put_u16le(uint8_t *p, uint16_t value) {
    p[0] = (uint8_t)(value & 0xFFu);
    p[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static inline uint16_t rmv_crc16_ccitt_false(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    size_t i;
    uint8_t bit;
    for (i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* Returns total bytes written, or 0 on invalid arguments. */
static inline size_t rmv_build_frame(uint8_t type, uint16_t seq,
                                     const uint8_t *payload, uint8_t payload_len,
                                     uint8_t *out, size_t out_capacity) {
    const size_t total = RMV_FRAME_OVERHEAD + (size_t)payload_len;
    size_t i;
    uint16_t crc;
    if (payload_len > RMV_MAX_PAYLOAD || out == NULL || out_capacity < total) {
        return 0u;
    }
    if (payload_len > 0u && payload == NULL) {
        return 0u;
    }
    out[0] = RMV_SOF_0;
    out[1] = RMV_SOF_1;
    out[2] = RMV_VERSION;
    out[3] = type;
    rmv_put_u16le(out + 4, seq);
    out[6] = payload_len;
    for (i = 0; i < payload_len; ++i) {
        out[7u + i] = payload[i];
    }
    crc = rmv_crc16_ccitt_false(out + 2, (size_t)5u + payload_len);
    rmv_put_u16le(out + 7u + payload_len, crc);
    return total;
}

static inline size_t rmv_build_set_color(uint16_t seq, uint8_t color,
                                         uint8_t *out, size_t out_capacity) {
    if (color != RMV_COLOR_RED && color != RMV_COLOR_BLUE) {
        return 0u;
    }
    return rmv_build_frame(RMV_MSG_SET_COLOR, seq, &color, 1u, out, out_capacity);
}

static inline size_t rmv_build_ping(uint16_t seq, uint8_t *out, size_t out_capacity) {
    return rmv_build_frame(RMV_MSG_PING, seq, NULL, 0u, out, out_capacity);
}

/* Returns 0 on success, -1 on a malformed payload. */
static inline int rmv_parse_aim(const uint8_t *payload, uint8_t payload_len, rmv_aim_t *out) {
    uint8_t flags;
    int16_t error_x;
    int16_t error_y;
    if (payload == NULL || out == NULL || payload_len != RMV_AIM_PAYLOAD_SIZE) {
        return -1;
    }
    flags = payload[13];
    if ((flags & (uint8_t)~0x01u) != 0u) {
        return -1;
    }
    if (payload[10] > RMV_STATE_LOST ||
        (payload[11] != RMV_COLOR_RED && payload[11] != RMV_COLOR_BLUE)) {
        return -1;
    }
    error_x = (int16_t)rmv_get_u16le(payload + 22);
    error_y = (int16_t)rmv_get_u16le(payload + 24);
    if (error_x < -1000 || error_x > 1000 || error_y < -1000 || error_y > 1000) {
        return -1;
    }
    if ((flags & 0x01u) != 0u) {
        if (payload[10] != RMV_STATE_TRACKING ||
            rmv_get_u16le(payload + 8) == 0u || payload[12] > 100u) {
            return -1;
        }
    } else {
        /* Canonical invalid frame: every tracking/geometry value is zero. */
        if (payload[10] == RMV_STATE_TRACKING || payload[12] != 0u ||
            rmv_get_u16le(payload + 8) != 0u ||
            rmv_get_u16le(payload + 14) != 0u ||
            rmv_get_u16le(payload + 16) != 0u ||
            rmv_get_u16le(payload + 18) != 0u ||
            rmv_get_u16le(payload + 20) != 0u ||
            error_x != 0 || error_y != 0) {
            return -1;
        }
    }
    out->uptime_ms = rmv_get_u32le(payload + 0);
    out->frame_seq = rmv_get_u32le(payload + 4);
    out->target_id = rmv_get_u16le(payload + 8);
    out->state = payload[10];
    out->color = payload[11];
    out->confidence = payload[12];
    out->valid = (uint8_t)(flags & 0x01u);
    out->center_x = rmv_get_u16le(payload + 14);
    out->center_y = rmv_get_u16le(payload + 16);
    out->width = rmv_get_u16le(payload + 18);
    out->height = rmv_get_u16le(payload + 20);
    out->error_x = error_x;
    out->error_y = error_y;
    return 0;
}

/* Returns 0 on success, -1 on a malformed ACK payload. */
static inline int rmv_parse_ack(const uint8_t *payload, uint8_t payload_len, rmv_ack_t *out) {
    if (payload == NULL || out == NULL || payload_len != 2u || payload[1] > RMV_ACK_UNSUPPORTED) {
        return -1;
    }
    out->acked_type = payload[0];
    out->result = payload[1];
    return 0;
}

static inline void rmv_parser_init(rmv_parser_t *parser) {
    if (parser != NULL) {
        parser->len = 0u;
    }
}

/*
 * Feed one UART byte. Returns:
 *   1  a complete, CRC-valid frame was written to *frame
 *   0  need more bytes
 *  -1  bad/noise bytes were discarded, keep feeding
 *
 * A frame may still be returned as 1 after earlier garbage in the same call.
 * This function is not thread-safe; call it from one UART RX context only.
 */
static inline int rmv_parser_push(rmv_parser_t *parser, uint8_t byte, rmv_frame_t *frame) {
    int dropped = 0;
    if (parser == NULL || frame == NULL) {
        return -1;
    }
    if (parser->len >= RMV_PARSER_BUFFER_SIZE) {
        parser->len = 0u;
        dropped = 1;
    }
    parser->buffer[parser->len++] = byte;
    for (;;) {
        uint8_t payload_len;
        size_t total;
        uint16_t received_crc;
        uint16_t computed_crc;
        if (parser->len == 0u) {
            return dropped ? -1 : 0;
        }
        if (parser->buffer[0] != RMV_SOF_0) {
            memmove(parser->buffer, parser->buffer + 1, (size_t)parser->len - 1u);
            parser->len--;
            dropped = 1;
            continue;
        }
        if (parser->len < 2u) {
            return dropped ? -1 : 0;
        }
        if (parser->buffer[1] != RMV_SOF_1) {
            memmove(parser->buffer, parser->buffer + 1, (size_t)parser->len - 1u);
            parser->len--;
            dropped = 1;
            continue;
        }
        if (parser->len < RMV_HEADER_SIZE) {
            return dropped ? -1 : 0;
        }
        payload_len = parser->buffer[6];
        if (parser->buffer[2] != RMV_VERSION || payload_len > RMV_MAX_PAYLOAD) {
            memmove(parser->buffer, parser->buffer + 1, (size_t)parser->len - 1u);
            parser->len--;
            dropped = 1;
            continue;
        }
        total = RMV_FRAME_OVERHEAD + (size_t)payload_len;
        if ((size_t)parser->len < total) {
            return dropped ? -1 : 0;
        }
        received_crc = rmv_get_u16le(parser->buffer + 7u + payload_len);
        computed_crc = rmv_crc16_ccitt_false(parser->buffer + 2, (size_t)5u + payload_len);
        if (received_crc != computed_crc) {
            memmove(parser->buffer, parser->buffer + 1, (size_t)parser->len - 1u);
            parser->len--;
            dropped = 1;
            continue;
        }
        frame->type = parser->buffer[3];
        frame->seq = rmv_get_u16le(parser->buffer + 4);
        frame->payload_len = payload_len;
        if (payload_len > 0u) {
            memcpy(frame->payload, parser->buffer + 7, payload_len);
        }
        parser->len = (uint16_t)((size_t)parser->len - total);
        if (parser->len > 0u) {
            memmove(parser->buffer, parser->buffer + total, parser->len);
        }
        return 1;
    }
}

#ifdef __cplusplus
}
#endif

#endif /* RM_VISION_LINK_H */

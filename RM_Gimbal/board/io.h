#pragma once
#include "pins.h"
#include "gimbal.h"
/* 每路 UART 有独立的接收环和单包发送缓冲。中断写 head，主循环写 tail。
 * 索引为 8 位，自然回绕到 0。保留一个空位区分满和空，最多存 255 个字节。 */
typedef struct {
    UART_HandleTypeDef uart;
    volatile uint8_t head, tail;
    uint8_t data[256], tx[448];
    /* 与 data 同下标的接收时间戳，单位 ms。 */
    uint32_t times[256];
    volatile uint32_t errors, overflow;
    volatile uint16_t sent, length;
    uint32_t skipped;
} Port;
extern Port camera, debug;
void uart_init(void);
bool pop(Port *p, uint8_t *byte, uint32_t *when);
void discard(Port *p);
void transmit(Port *p, const void *data, size_t n);
void peripherals(void);
void pwm_off(void);
bool pwm_begin(void);
void pwm_update(const Gimbal *g);
uint8_t read_buttons(void);
void indicators(bool alarm, bool automatic, bool online);
void sensors(uint32_t now);
extern Battery battery;
typedef struct {
    bool online;
    uint8_t id;
    /* 传感器原始计数，未换算成物理量。 */
    int16_t ax, ay, az, gx, gy, gz;
    uint32_t errors, reads;
} Imu;
extern Imu imu;
void pin(GPIO_TypeDef *port, uint16_t mask, uint32_t mode, uint32_t pull);
void require_ok(HAL_StatusTypeDef status);

void sensors_init(void);

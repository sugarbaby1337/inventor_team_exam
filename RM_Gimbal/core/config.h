#pragma once
/* 单位统一为毫度、毫秒、微秒、毫伏。数值是起点，须按实物标定。 */

/* 算法按半幅归一化。还原到这组基准像素后再使用各轴的增益。 */
#define IMAGE_W 640
#define IMAGE_H 480

/* 依次限制半包字节间隔、串口排队时间和距上次有效目标的时间。 */
#define FRAME_GAP_MS 30u
#define QUEUE_AGE_MS 50u
#define LOST_MS 150u

/* 启动先自检再等待零位稳定。LOOP_CAP_MS 限制一次能补算的时间。 */
#define CHECK_MS 600u
#define SETTLE_MS 900u
#define LOOP_CAP_MS 20u

/* DPS 为度/秒，STEP_MD 为串口点动一次的毫度数，FRAME_US 为 PWM 周期。 */
#define MANUAL_DPS 35
#define HOME_DPS 55
#define STEP_MD 2000
#define FRAME_US 20000u

/* 分压上臂接电池，下臂接地。阻值单位 kΩ，告警与解除用两个阈值防抖。 */
#define ADC_REF_MV 3300u
#define R_TOP_K 20u
#define R_BOTTOM_K 10u
#define LOW_MV 6800u
#define CLEAR_MV 7100u
#define ADC_STALE_MS 350u

/* 填 7 位地址，调用 HAL 时才左移。两路 UART 均为 8N1。 */
#define IMU_ADDR7 0x68u
#define BAUD 115200u

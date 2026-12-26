#pragma once
#include "stm32f1xx_hal.h"
#include "config.h"
#ifndef PRODUCT
#define PRODUCT 0
#endif
/* 必须逐项复核。学习板永远不启动 PWM。禁止用命令行绕开这些条件。 */
#define WIRING_VERIFIED 0
#define DIVIDER_VERIFIED 0
#define SERVOS_CALIBRATED 0
#define ENABLE_AXES 0        /* bit0 航向，bit1 俯仰 */
#define CH3_SCOPE_ONLY 0     /* 1 仅在第三路空载测量固定脉宽 */
#define CH3_US 1500u
#if !PRODUCT && (ENABLE_AXES || CH3_SCOPE_ONLY)
#error "Learning board RGB nets are reserved"
#endif
#if (ENABLE_AXES || CH3_SCOPE_ONLY) && !(WIRING_VERIFIED && DIVIDER_VERIFIED)
#error "Verify project wiring and battery divider first"
#endif
#if ENABLE_AXES && (!SERVOS_CALIBRATED || ENABLE_AXES > 3 || ENABLE_AXES < 0)
#error "Calibrate both axes and select a valid channel mask"
#endif
#if CH3_SCOPE_ONLY && (ENABLE_AXES || CH3_US < 500 || CH3_US > 2500)
#error "Only isolated CH3 bench test allowed"
#endif

/* 1.2 主控板 P1。底板未提供。更换外设时同步修改底层时钟、中断和重映射。 */
/* UART、航向、俯仰和电池采样在 GPIOA，第三路 PWM 在 GPIOB。 */
#define VISION_TX GPIO_PIN_2
#define VISION_RX GPIO_PIN_3
#define DEBUG_TX GPIO_PIN_9
#define DEBUG_RX GPIO_PIN_10
#define YAW_PIN GPIO_PIN_6
#define PITCH_PIN GPIO_PIN_7
#define AUX_PIN GPIO_PIN_0
#define BATT_PIN GPIO_PIN_1
#define BATT_CHANNEL ADC_CHANNEL_1
/* 以下均在 GPIOB，I²C1 需重映射，LED 和按键为低电平有效。 */
#define I2C_PINS (GPIO_PIN_8 | GPIO_PIN_9)
#define KEY_MODE GPIO_PIN_10
#define KEY_MINUS GPIO_PIN_11
#define KEY_PLUS GPIO_PIN_12
#define LED_LOW GPIO_PIN_5
#define LED_AUTO GPIO_PIN_6
#define LED_IMU GPIO_PIN_7

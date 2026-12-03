/**
 * @file    app_hw.h
 * @brief   Extra hardware used by the lab application: TIM9 / TIM10 / TIM11
 *          and the user button (PA0) configured as EXTI0 on both edges.
 *
 * NOTE (added for the homework): these peripherals are configured by hand in
 * app_hw.c, instead of in CubeMX, so that re-running stm32pio does not touch
 * them. See the comments in app_hw.c for the details of every timer.
 */
#ifndef APP_HW_H
#define APP_HW_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Timer tick used by all the timers: 10 kHz (0.1 ms resolution).            */
#define TIMER_TICK_HZ   10000U

extern TIM_HandleTypeDef htim9;   /* Stopwatch used to measure the button press */
extern TIM_HandleTypeDef htim10;  /* PWM generation (LED BLINK)                 */
extern TIM_HandleTypeDef htim11;  /* 10 ms accelerometer sampling period        */

void app_hw_init(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_HW_H */

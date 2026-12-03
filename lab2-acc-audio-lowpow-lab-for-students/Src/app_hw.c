/**
 * @file    app_hw.c
 * @brief   Timers + user button configuration and their IRQ handlers.
 *
 * All the timers are on the APB2 bus. With the clock tree configured in
 * SystemClock_Config() (HCLK = 168 MHz, APB2 prescaler = /2) the timer clock
 * of APB2 timers is 168 MHz (the x2 rule applies when the prescaler is != 1).
 *
 * Every timer uses PSC = 16799, so the counter runs at 168 MHz / 16800 = 10 kHz.
 * The timers are 16 bit, so the maximum interval is 65536 ticks = 6.5536 s.
 *
 *   TIM10 : PWM for the LED BLINK. ARR is rewritten at each update event
 *           (ON time / OFF time), see handle_timer10() in main.c.
 *   TIM11 : ARR = 99 -> update event every 100 ticks = 10 ms (accelerometer).
 *   TIM9  : free stopwatch (ARR = 65535) started on button press and stopped
 *           on button release. Overflows are counted in main.c.
 */
#include "app_hw.h"
#include "stm32f4_discovery.h"   /* KEY_BUTTON_PIN / KEY_BUTTON_GPIO_PORT */

TIM_HandleTypeDef htim9;
TIM_HandleTypeDef htim10;
TIM_HandleTypeDef htim11;

/* Prescaler that gives a 10 kHz tick from the 168 MHz APB2 timer clock */
#define TIMER_PRESCALER   (168000000U / TIMER_TICK_HZ - 1U)

static void timer_base_init(TIM_HandleTypeDef *h, TIM_TypeDef *inst, uint32_t period)
{
  h->Instance               = inst;
  h->Init.Prescaler         = TIMER_PRESCALER;
  h->Init.CounterMode       = TIM_COUNTERMODE_UP;
  h->Init.Period            = period;
  h->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  h->Init.RepetitionCounter = 0;
  /* Preload disabled: a new ARR value is effective immediately. This is
   * required by the PWM generation, where ARR is changed at every period. */
  h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(h) != HAL_OK)
  {
    Error_Handler();
  }
}

void app_hw_init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* ---- LEDs (LED4 green, LED3 orange, LED5 red, LED6 blue) ----------- */
  BSP_LED_Init(LED3);
  BSP_LED_Init(LED4);
  BSP_LED_Init(LED5);
  BSP_LED_Init(LED6);

  /* ---- User button PA0: interrupt on BOTH edges ---------------------- */
  /* BSP_PB_Init(BUTTON_MODE_EXTI) only gives the rising edge, but we need
   * the falling edge too to measure for how long the button was held.   */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitStruct.Pin   = KEY_BUTTON_PIN;
  GPIO_InitStruct.Mode  = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(KEY_BUTTON_GPIO_PORT, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  /* ---- Timers -------------------------------------------------------- */
  timer_base_init(&htim10, TIM10, 9999);    /* 1 s, overwritten at run time */
  timer_base_init(&htim11, TIM11, 99);      /* 100 ticks @10 kHz = 10 ms    */
  timer_base_init(&htim9,  TIM9,  65535);   /* stopwatch, 6.55 s full scale */
}

/* Called by HAL_TIM_Base_Init(): clock and NVIC of each timer */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM9)
  {
    __HAL_RCC_TIM9_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM1_BRK_TIM9_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_BRK_TIM9_IRQn);
  }
  else if (htim->Instance == TIM10)
  {
    __HAL_RCC_TIM10_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);
  }
  else if (htim->Instance == TIM11)
  {
    __HAL_RCC_TIM11_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM1_TRG_COM_TIM11_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_TRG_COM_TIM11_IRQn);
  }
}

/* ---- Interrupt handlers (they only forward to the HAL, the real work is
 *      done in the callbacks of main.c, which just set flags) ------------- */
void TIM1_BRK_TIM9_IRQHandler(void)     { HAL_TIM_IRQHandler(&htim9);  }
void TIM1_UP_TIM10_IRQHandler(void)     { HAL_TIM_IRQHandler(&htim10); }
void TIM1_TRG_COM_TIM11_IRQHandler(void){ HAL_TIM_IRQHandler(&htim11); }
void EXTI0_IRQHandler(void)             { HAL_GPIO_EXTI_IRQHandler(KEY_BUTTON_PIN); }

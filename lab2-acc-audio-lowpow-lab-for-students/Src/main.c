/* USER CODE BEGIN Header */
/**
******************************************************************************
* @file           : main.c
* @brief          : Main program body
******************************************************************************
* @attention
*
* Copyright (c) 2025 STMicroelectronics.
* All rights reserved.
*
* This software is licensed under terms that can be found in the LICENSE file
* in the root directory of this software component.
* If no LICENSE file comes with this software, it is provided AS-IS.
*
******************************************************************************
*/
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "i2s.h"
#include "spi.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "cs43l22.h"
#include "math.h"

#include "stm32f4_discovery.h"
#include "stm32f4_discovery_accelerometer.h"

// Added: string handling, USB handle (to know when a transmission ended) and
// the timers / button / LEDs module (app_hw.c)
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "usb_device.h"
#include "app_hw.h"

// Handle of the USB device, defined in usb_device.c
extern USBD_HandleTypeDef hUsbDeviceFS;
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256

// ---- Audio -------------------------------------------------------------
// Modified: the audio frequency is now computed from the PWM frequency, so
// the old fixed FAST/SLOW_SIN_FREQ macros are replaced by these ones.
#define SAMPLING_RATE        48000
#define AUDIO_HZ_PER_PWM_HZ  500     // 1 Hz of PWM -> 500 Hz of audio
#define AUDIO_MIN_HZ         100     // limits to keep the sine audible and
#define AUDIO_MAX_HZ         8000    // the buffer small
#define AUDIO_BUFFER_LENGTH (SAMPLING_RATE / AUDIO_MIN_HZ)  // stereo frames
#define AUDIO_AMPLITUDE      10000

// ---- PWM ---------------------------------------------------------------
// Periods are expressed in timer ticks (TIMER_TICK_HZ = 10 kHz, so 1 tick = 0.1 ms)
#define PWM_MIN_PERIOD_TICKS ((AUDIO_HZ_PER_PWM_HZ * TIMER_TICK_HZ) / AUDIO_MAX_HZ) // 625  -> 16 Hz
#define PWM_MAX_PERIOD_TICKS ((AUDIO_HZ_PER_PWM_HZ * TIMER_TICK_HZ) / AUDIO_MIN_HZ) // 50000 -> 0.2 Hz
#define N_FREQ_PRESETS       3
#define N_DUTY_PRESETS       3

// ---- LEDs ----------------------------------------------------------------
#define LED_BLINK  LED6   // blue: PWM / manual LED
#define LED_ACC_X  LED4   // green : X axis is the largest
#define LED_ACC_Y  LED5   // red   : Y axis is the largest
#define LED_ACC_Z  LED3   // orange: Z axis is the largest

#define BTN_DEBOUNCE_MS 30

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed (PWM)
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Timer 11 Period elapsed (10 ms, accelerometer)
const uint8_t ISR_FLAG_BTN   = 0x08;  // Added: user button edge

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;

// Buffer for command
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE]; // Stable buffer for main

// Audio buffer (stereo, interleaved). Sized for the lowest audio frequency.
int16_t buffer_audio[2 * AUDIO_BUFFER_LENGTH];

// ---- Added: application state --------------------------------------------
typedef enum { LED_MODE_PWM = 0, LED_MODE_MANUAL } led_mode_t;

// PWM configuration. Periods in timer ticks.
static const uint32_t freq_presets_ticks[N_FREQ_PRESETS] = { 10000, 5000, 2500 }; // 1 Hz (slow), 2 Hz (medium), 4 Hz (fast)
static const uint8_t  duty_presets[N_DUTY_PRESETS]       = { 25, 50, 75 };       // %
static int8_t   freq_idx = 0;                       // -1 = custom (set with pwmman)
static uint8_t  duty_idx = 1;
static uint32_t pwm_period_ticks = 10000;
static uint8_t  pwm_phase_on = 0;                   // current PWM phase (1 = LED on)
static led_mode_t led_mode = LED_MODE_PWM;

// Button measurement (pwmman). Written in the EXTI callback, read in main.
static volatile uint8_t  pwm_man_waiting = 0;       // main -> ISR: waiting for a press
static volatile uint8_t  btn_timing = 0;            // ISR: TIM9 is running
static volatile uint32_t tim9_overflows = 0;        // ISR: TIM9 roll-overs
static volatile uint32_t press_ticks = 0;           // ISR -> main: measured time
static volatile uint8_t  btn_events = 0;            // ISR -> main
static volatile uint8_t  btn_wakeup = 0;            // ISR -> go_to_stop(): woken by button
static uint32_t btn_last_edge_ms = 0;
#define BTN_EVENT_PRESS    0x01
#define BTN_EVENT_RELEASE  0x02

// Accelerometer
static uint8_t acc_enabled = 0;
static uint8_t acc_initialized = 0;

// Audio
static uint8_t audio_muted = 0;
static uint8_t audio_dirty = 0;     // buffer must be regenerated when unmuting
static uint8_t audio_ready = 0;     // codec has been initialized

// Buffer for the answers to the PC. CDC_Transmit_FS keeps the pointer until
// the transfer is done, so it has to be static.
static uint8_t tx_buffer[160];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

// Interrupt handlers (the real work done in the main loop)
void handle_new_line();
void handle_timer10();     // Added: PWM
void handle_timer11();     // Added: accelerometer
void handle_button();      // Added: user button

// Commands
void go_to_stop();
void go_to_standby();      // Added
static void change_freq(void);
static void change_duty(void);
static void start_pwm_manual(void);
static void set_led_mode(led_mode_t mode);
static void led_blink_manual(uint8_t on);
static void accelerometer_enable(uint8_t enable);
static void audio_mute(uint8_t mute);
static void print_status(void);
static void print_help(void);

// Helper functions
void init_codec_and_play();
static void usb_print(const char *msg);
static void pwm_apply_led_phase(void);
static void audio_update(void);
static void audio_restart(void);
static uint32_t audio_frequency_hz(void);
static void leds_acc_off(void);
static void leds_all_off(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */

  // Added: after a standby the CPU restarts as after a reset. We clear the
  // standby / wake-up flags so the next standby request works normally.
  if (__HAL_PWR_GET_FLAG(PWR_FLAG_SB) != RESET)
  {
    __HAL_PWR_CLEAR_FLAG(PWR_FLAG_SB);
  }
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);

  // Added: LEDs, button (EXTI) and timers TIM9 / TIM10 / TIM11
  app_hw_init();

  // Added: audio codec + sine wave generated from the PWM frequency
  init_codec_and_play();

  // Added: start the PWM on the LED BLINK (default mode is PWM)
  set_led_mode(LED_MODE_PWM);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // Modified: race-free version of the "callbacks, flags and main loop"
    // pattern (see Appendix A of the guide).
    // We disable the interrupts at CPU level while we look at the flags.
    // An interrupt that arrives in the meantime stays pending in the NVIC and
    // WFI returns immediately, so we can never go to sleep with a flag lost.
    uint8_t flags;
    __disable_irq();
    if (isr_flags == 0)
    {
      // Nothing to do: go to sleep, waiting for interrupt (WFI).
      HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);
      __enable_irq();   // the pending interrupt is served here, sets its flag
      continue;
    }
    // Take a snapshot of the flags and clear them in one atomic step
    flags = isr_flags;
    isr_flags = 0;
    __enable_irq();

    // After waking up, check what is the interrupt that woke us up
    if (flags & ISR_FLAG_TIM10)
    {
      handle_timer10();
    }

    if (flags & ISR_FLAG_TIM11)
    {
      handle_timer11();
    }

    if (flags & ISR_FLAG_BTN)
    {
      handle_button();
    }

    // This is needed for the UART transmission
    if (flags & ISR_FLAG_RX)
    {
      handle_new_line();
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// All of this is used to manage commands from serial interface
static uint8_t line_buffer[LINE_BUFFER_SIZE];
static uint32_t line_len = 0;
void CDC_ReceiveCallBack(uint8_t *buf, uint32_t len)
{
  // Prevent overflow, does not handle the command
  if (line_len + len >= LINE_BUFFER_SIZE)
  {
    line_len = 0;
    return;
  }

  // Append received chunk
  memcpy(&line_buffer[line_len], buf, len);
  line_len += len;

  // Process all complete lines
  while (1)
  {
    // Look for '\n' or '\r' inside line_buffer
    uint8_t *line_feed = memchr(line_buffer, '\n', line_len);
    if (line_feed == NULL){
      line_feed = memchr(line_buffer, '\r', line_len);
      if (line_feed == NULL)
      break;
    }

    // Replace \n or \r by terminator
    *line_feed = '\0';

    // Remove optional '\r' in case input was \r\n
    if (line_feed > line_buffer && *(line_feed - 1) == '\r')
    *(line_feed - 1) = '\0';

    uint32_t processed = (line_feed + 1) - line_buffer;

    // Signal the main that there is a new line ready to be checked
    memcpy(line_ready_buffer, line_buffer, processed);
    isr_flags |= ISR_FLAG_RX;

    // Move leftover bytes to start
    line_len -= processed;
    memmove(line_buffer, line_buffer + processed, line_len);
  }
}

/* ===========================================================================
 *  Interrupt callbacks (ONLY set flags / take a timestamp, nothing else)
 * ========================================================================= */

// Timer period elapsed (TIM10: PWM, TIM11: accelerometer, TIM9: stopwatch)
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM10)
  {
    isr_flags |= ISR_FLAG_TIM10;
  }
  else if (htim->Instance == TIM11)
  {
    isr_flags |= ISR_FLAG_TIM11;
  }
  else if (htim->Instance == TIM9)
  {
    // The stopwatch rolled over (more than 6.55 s): count it, so that long
    // presses are measured correctly.
    tim9_overflows++;
  }
}

// User button (PA0, EXTI0, rising + falling edge)
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin != KEY_BUTTON_PIN)
  {
    return;
  }

  // Used by go_to_stop() to know that it was the button that woke us up
  btn_wakeup = 1;

  // Software debounce: ignore edges closer than BTN_DEBOUNCE_MS to the last one
  uint32_t now = HAL_GetTick();
  if ((now - btn_last_edge_ms) < BTN_DEBOUNCE_MS)
  {
    return;
  }
  btn_last_edge_ms = now;

  if (HAL_GPIO_ReadPin(KEY_BUTTON_GPIO_PORT, KEY_BUTTON_PIN) == GPIO_PIN_SET)
  {
    // Button pressed
    btn_events |= BTN_EVENT_PRESS;
    if (pwm_man_waiting)
    {
      // Start measuring the time the button is held (stopwatch TIM9)
      tim9_overflows = 0;
      __HAL_TIM_SET_COUNTER(&htim9, 0);
      __HAL_TIM_CLEAR_FLAG(&htim9, TIM_FLAG_UPDATE);
      HAL_TIM_Base_Start_IT(&htim9);
      btn_timing = 1;
    }
  }
  else
  {
    // Button released
    if (btn_timing)
    {
      HAL_TIM_Base_Stop_IT(&htim9);
      btn_timing = 0;
      // An overflow may be pending but not served yet: count it here
      if (__HAL_TIM_GET_FLAG(&htim9, TIM_FLAG_UPDATE) != RESET)
      {
        __HAL_TIM_CLEAR_FLAG(&htim9, TIM_FLAG_UPDATE);
        tim9_overflows++;
      }
      press_ticks = tim9_overflows * 65536UL + __HAL_TIM_GET_COUNTER(&htim9);
      btn_events |= BTN_EVENT_RELEASE;
    }
  }
  isr_flags |= ISR_FLAG_BTN;
}

/* ===========================================================================
 *  Helpers
 * ========================================================================= */

// Send a text to the PC through the virtual com port
static void usb_print(const char *msg)
{
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  if (hcdc == NULL)
  {
    return; // USB not configured by the host
  }

  // Wait (at most 20 ms) until the previous transmission has finished. Without
  // this, CDC_Transmit_FS returns USBD_BUSY and the message is lost.
  uint32_t start = HAL_GetTick();
  while (hcdc->TxState != 0 && (HAL_GetTick() - start) < 20)
  {
  }
  if (hcdc->TxState != 0)
  {
    return;
  }

  size_t len = strlen(msg);
  if (len >= sizeof(tx_buffer))
  {
    len = sizeof(tx_buffer) - 1;
  }
  memcpy(tx_buffer, msg, len);
  CDC_Transmit_FS(tx_buffer, (uint16_t)len);
}

static void leds_acc_off(void)
{
  BSP_LED_Off(LED_ACC_X);
  BSP_LED_Off(LED_ACC_Y);
  BSP_LED_Off(LED_ACC_Z);
}

static void leds_all_off(void)
{
  leds_acc_off();
  BSP_LED_Off(LED_BLINK);
}

// Audio frequency (Hz) proportional to the PWM frequency, limited to a sane range
static uint32_t audio_frequency_hz(void)
{
  uint32_t f = (AUDIO_HZ_PER_PWM_HZ * TIMER_TICK_HZ) / pwm_period_ticks;
  if (f < AUDIO_MIN_HZ) f = AUDIO_MIN_HZ;
  if (f > AUDIO_MAX_HZ) f = AUDIO_MAX_HZ;
  return f;
}

// Fill the buffer with exactly one period of the sine (so that it loops without
// clicks in the circular DMA buffer) and return the number of stereo frames
static uint32_t audio_fill_buffer(void)
{
  uint32_t f = audio_frequency_hz();
  uint32_t frames = (SAMPLING_RATE + f / 2) / f;   // samples per period (rounded)
  for (uint32_t i = 0; i < frames; i++)
  {
    int16_t v = (int16_t)(AUDIO_AMPLITUDE * sinf(2.0f * 3.14159265f * (float)i / (float)frames));
    buffer_audio[2 * i]     = v;   // left
    buffer_audio[2 * i + 1] = v;   // right
  }
  return frames;
}

// (Re)start the playback with the buffer matching the current PWM frequency.
// The DMA length is fixed when it starts, so to change the frequency it has to be restarted.
static void audio_restart(void)
{
  codec_state st = get_cs43l22_state();
  if (st == PLAY || st == PAUSE || st == RESUME)
  {
    cs43l22_stop();
  }
  uint32_t frames = audio_fill_buffer();
  cs43l22_play(buffer_audio, 2 * frames);
  audio_dirty = 0;
  if (audio_muted)
  {
    cs43l22_mute();   // cs43l22_play() un-mutes the output
  }
}

// Called every time the PWM frequency changes
static void audio_update(void)
{
  if (!audio_ready)
  {
    return;
  }
  if (audio_muted)
  {
    audio_dirty = 1;   // avoid a click, it is applied when un-muting
  }
  else
  {
    audio_restart();
  }
}

/* ===========================================================================
 *  PWM on LED BLINK (TIM10)
 * ========================================================================= */

// ON / OFF time of the current PWM configuration, in ticks
static uint32_t pwm_phase_ticks(uint8_t on)
{
  uint32_t on_ticks = (pwm_period_ticks * duty_presets[duty_idx]) / 100;
  if (on_ticks < 1) on_ticks = 1;
  uint32_t t = on ? on_ticks : (pwm_period_ticks - on_ticks);
  return (t < 1) ? 1 : t;
}

// Load the ARR with the length of the current phase and update the LED
static void pwm_apply_led_phase(void)
{
  uint32_t ticks = pwm_phase_ticks(pwm_phase_on);
  __HAL_TIM_SET_AUTORELOAD(&htim10, ticks - 1);
  // If the main loop was late and the counter is already past the new ARR, it
  // would have to count up to 65535: restart the phase instead.
  if (__HAL_TIM_GET_COUNTER(&htim10) >= ticks)
  {
    __HAL_TIM_SET_COUNTER(&htim10, 0);
  }
  if (led_mode == LED_MODE_PWM)
  {
    if (pwm_phase_on) BSP_LED_On(LED_BLINK);
    else              BSP_LED_Off(LED_BLINK);
  }
}

/**
* @brief TIM10 period elapsed: the PWM changes phase (ON <-> OFF)
*/
void handle_timer10()
{
  if (led_mode != LED_MODE_PWM)
  {
    return; // stale flag, the timer was stopped
  }
  pwm_phase_on = !pwm_phase_on;
  pwm_apply_led_phase();
}

static void set_led_mode(led_mode_t mode)
{
  led_mode = mode;
  if (mode == LED_MODE_PWM)
  {
    // Start with the ON phase
    HAL_TIM_Base_Stop_IT(&htim10);
    pwm_phase_on = 1;
    __HAL_TIM_SET_COUNTER(&htim10, 0);
    pwm_apply_led_phase();
    // HAL_TIM_Base_Init() leaves the update flag set: clear it, otherwise an
    // interrupt fires as soon as the timer is started
    __HAL_TIM_CLEAR_FLAG(&htim10, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim10);
  }
  else
  {
    // Manual mode: the timer is not needed, so it is stopped (less wake-ups)
    HAL_TIM_Base_Stop_IT(&htim10);
    BSP_LED_Off(LED_BLINK);
  }
}

static void led_blink_manual(uint8_t on)
{
  if (on) BSP_LED_On(LED_BLINK);
  else    BSP_LED_Off(LED_BLINK);
}

static void change_freq(void)
{
  freq_idx = (freq_idx + 1) % N_FREQ_PRESETS;   // from "custom" (-1) goes to preset 0
  pwm_period_ticks = freq_presets_ticks[freq_idx];
  audio_update();
}

static void change_duty(void)
{
  duty_idx = (duty_idx + 1) % N_DUTY_PRESETS;
  // New duty applies from the next phase of the PWM
}

static void start_pwm_manual(void)
{
  pwm_man_waiting = 1;
  btn_events = 0;
}

/* ===========================================================================
 *  User button (flag handler)
 * ========================================================================= */
void handle_button()
{
  // Atomic copy of the information set by the EXTI callback
  __disable_irq();
  uint8_t ev = btn_events;
  uint32_t ticks = press_ticks;
  btn_events = 0;
  __enable_irq();

  if ((ev & BTN_EVENT_RELEASE) && pwm_man_waiting)
  {
    pwm_man_waiting = 0;

    // The time the button was held is the new period of the PWM
    char msg[96];
    uint32_t period = ticks;
    const char *note = "";
    if (period < PWM_MIN_PERIOD_TICKS)      { period = PWM_MIN_PERIOD_TICKS; note = " (limited to minimum)"; }
    else if (period > PWM_MAX_PERIOD_TICKS) { period = PWM_MAX_PERIOD_TICKS; note = " (limited to maximum)"; }

    pwm_period_ticks = period;
    freq_idx = -1;                       // custom frequency
    audio_update();

    snprintf(msg, sizeof(msg), "New PWM period: %lu ms%s\r\n",
             (unsigned long)(period * 1000UL / TIMER_TICK_HZ), note);
    usb_print(msg);
  }
  else if ((ev & BTN_EVENT_PRESS) && !pwm_man_waiting && led_mode == LED_MODE_MANUAL)
  {
    // In manual mode the button toggles the LED BLINK
    BSP_LED_Toggle(LED_BLINK);
  }
}

/* ===========================================================================
 *  Accelerometer (TIM11 every 10 ms)
 * ========================================================================= */
static void accelerometer_enable(uint8_t enable)
{
  if (enable)
  {
    if (!acc_initialized)
    {
      if (BSP_ACCELERO_Init() != ACCELERO_OK)
      {
        usb_print("Error: accelerometer not found\r\n");
        return;
      }
      acc_initialized = 1;
    }
    acc_enabled = 1;
    __HAL_TIM_SET_COUNTER(&htim11, 0);
    __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);   // see set_led_mode()
    HAL_TIM_Base_Start_IT(&htim11);
    usb_print("Accelerometer enabled\r\n");
  }
  else
  {
    acc_enabled = 0;
    HAL_TIM_Base_Stop_IT(&htim11);
    leds_acc_off();
    usb_print("Accelerometer disabled\r\n");
  }
}

/**
* @brief TIM11 period elapsed (10 ms): read the accelerometer and light the LED
*        of the axis with the highest absolute value
*/
void handle_timer11()
{
  if (!acc_enabled)
  {
    return; // stale flag
  }

  static int16_t xyz[3];
  BSP_ACCELERO_GetXYZ(xyz);

  int32_t ax = abs((int)xyz[0]);
  int32_t ay = abs((int)xyz[1]);
  int32_t az = abs((int)xyz[2]);

  leds_acc_off();
  if (ax == 0 && ay == 0 && az == 0)
  {
    return; // all zero: all LEDs off
  }

  if (ax >= ay && ax >= az)      BSP_LED_On(LED_ACC_X);
  else if (ay >= az)             BSP_LED_On(LED_ACC_Y);
  else                           BSP_LED_On(LED_ACC_Z);

  // added this piece of code to read the accelometer data while it is on
  static uint8_t print_div = 0;
  if (++print_div >= 10)
  {
    print_div = 0;
    char msg[64];
    snprintf(msg, sizeof(msg), "X=%d Y=%d Z=%d\r\n", xyz[0], xyz[1], xyz[2]);
    usb_print(msg);
  }
}

/* ===========================================================================
 *  Audio
 * ========================================================================= */
static void audio_mute(uint8_t mute)
{
  if (!audio_ready)
  {
    return;
  }
  audio_muted = mute;
  if (mute)
  {
    cs43l22_mute();
  }
  else if (audio_dirty)
  {
    audio_restart();       // regenerates the sine and un-mutes
  }
  else
  {
    cs43l22_unmute();
  }
}

void init_codec_and_play()
{
  // Modified: the sine is now generated by audio_restart(), from the PWM frequency
  if (cs43l22_init() != 0)
  {
    audio_ready = 0;
    return;
  }
  audio_ready = 1;
  audio_restart();
}

/* ===========================================================================
 *  Commands from the PC
 * ========================================================================= */
static void print_status(void)
{
  char msg[128];
  uint32_t f_mhz = (1000UL * TIMER_TICK_HZ) / pwm_period_ticks;   // PWM frequency in mHz
  snprintf(msg, sizeof(msg), "PWM %lu.%03lu Hz, duty %u%%, audio %lu Hz%s, LED %s, acc %s\r\n",
           (unsigned long)(f_mhz / 1000), (unsigned long)(f_mhz % 1000),
           (unsigned)duty_presets[duty_idx],
           (unsigned long)audio_frequency_hz(), audio_muted ? " (muted)" : "",
           led_mode == LED_MODE_PWM ? "pwm" : "manual",
           acc_enabled ? "on" : "off");
  usb_print(msg);
}

static void print_help(void)
{
  // Split in several messages: each one has to fit in tx_buffer
  usb_print("Commands: stop standby changefreq changedut pwmman\r\n");
  usb_print("ledpwm ledman ledon ledoff accon accoff mute unmute status help\r\n");
}

/**
* @brief  Handle possible new command
* @retval None
*/
void handle_new_line()
{
  // Take a copy: the CDC callback can overwrite line_ready_buffer at any time
  char cmd[LINE_BUFFER_SIZE];
  __disable_irq();
  memcpy(cmd, line_ready_buffer, sizeof(cmd));
  __enable_irq();
  cmd[sizeof(cmd) - 1] = '\0';

  // Remove trailing spaces
  size_t n = strlen(cmd);
  while (n > 0 && (cmd[n - 1] == ' ' || cmd[n - 1] == '\t'))
  {
    cmd[--n] = '\0';
  }

  if (n == 0)
  {
    return; // empty line (just Enter, or the '\n' after a '\r'): ignore
  }

  if (strcmp(cmd, "changefreq") == 0)
  {
    change_freq();
    print_status();
  }
  else if (strcmp(cmd, "changedut") == 0)
  {
    change_duty();
    print_status();
  }
  else if (strcmp(cmd, "pwmman") == 0)
  {
    start_pwm_manual();
    usb_print("Press the user button for the desired PWM period and release it\r\n");
  }
  else if (strcmp(cmd, "ledpwm") == 0)
  {
    set_led_mode(LED_MODE_PWM);
    usb_print("LED BLINK in PWM mode\r\n");
  }
  else if (strcmp(cmd, "ledman") == 0)
  {
    set_led_mode(LED_MODE_MANUAL);
    usb_print("LED BLINK in manual mode\r\n");
  }
  else if (strcmp(cmd, "ledon") == 0 || strcmp(cmd, "ledoff") == 0)
  {
    if (led_mode != LED_MODE_MANUAL)
    {
      usb_print("Error: LED BLINK is in PWM mode, use ledman first\r\n");
    }
    else
    {
      led_blink_manual(strcmp(cmd, "ledon") == 0);
      usb_print("OK\r\n");
    }
  }
  else if (strcmp(cmd, "accon") == 0)
  {
    accelerometer_enable(1);
  }
  else if (strcmp(cmd, "accoff") == 0)
  {
    accelerometer_enable(0);
  }
  else if (strcmp(cmd, "mute") == 0)
  {
    audio_mute(1);
    usb_print("Audio muted\r\n");
  }
  else if (strcmp(cmd, "unmute") == 0)
  {
    audio_mute(0);
    usb_print("Audio un-muted\r\n");
  }
  else if (strcmp(cmd, "stop") == 0)
  {
    go_to_stop();
  }
  else if (strcmp(cmd, "standby") == 0)
  {
    go_to_standby();
  }
  else if (strcmp(cmd, "status") == 0)
  {
    print_status();
  }
  else if (strcmp(cmd, "help") == 0)
  {
    print_help();
  }
  else
  {
    // If we receive an unknown command, we send an error message back to the PC
    usb_print("Unknown command (type help)\r\n");
  }
}

/* ===========================================================================
 *  Low power modes
 * ========================================================================= */

/**
* @brief Go to stop mode. The user button wakes the board up.
* @retval None
*/
void go_to_stop()
{
  usb_print("Entering stop mode, press the user button to wake up\r\n");
  HAL_Delay(20); // let the USB transmission finish

  // Modified (was a TODO): all the user LEDs are off in stop mode, to avoid
  // noise and to save power. The state of the PWM is kept, the timers are
  // frozen while the clocks are stopped and continue after the wake-up.
  leds_all_off();
  pwm_man_waiting = 0;

  // To avoid noise during stop mode
  cs43l22_stop();

  // Required otherwise the audio wont work after wakeup
  HAL_I2S_DeInit(&hi2s3);

  // We disable the systick interrupt before going to stop (1ms tick)
  // Otherwise we would be woken up every 1ms
  HAL_SuspendTick();

  // Added: stay in stop mode until the wake up really comes from the button
  // (any other interrupt that was already pending would wake the CPU up too)
  btn_wakeup = 0;
  do
  {
    HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);
  } while (!btn_wakeup);

  // We need to reconfigure the system clock after waking up.
  // After exiting from stop mode, the system clock is reset to the default
  // which is not the same we configure in cubeMx, so we do it as done
  // during the init, by calling SystemClock_Config().
  SystemClock_Config();
  HAL_ResumeTick();

  // Added: the press that woke us up must not be interpreted as a command
  // for the manual LED (toggle) or for pwmman.
  __disable_irq();
  btn_events = 0;
  isr_flags &= ~ISR_FLAG_BTN;
  __enable_irq();
  btn_last_edge_ms = HAL_GetTick();

  // Required otherwise the audio wont work after wakeup
  MX_I2S3_Init();

  init_codec_and_play();

  // Added: restore the LED BLINK and the accelerometer LEDs according to the mode
  if (led_mode == LED_MODE_PWM)
  {
    pwm_apply_led_phase();
  }

  usb_print("Woke up from stop mode\r\n");
}

/**
* @brief Go to standby mode. Only the reset button wakes the board up, and
*        the firmware starts again from the beginning (SRAM is lost).
* @retval None
*/
void go_to_standby()
{
  usb_print("Entering standby mode, press the reset button to wake up\r\n");
  HAL_Delay(20); // let the USB transmission finish

  // Everything off: LEDs, timers, audio codec and USB
  leds_all_off();
  HAL_TIM_Base_Stop_IT(&htim10);
  HAL_TIM_Base_Stop_IT(&htim11);
  HAL_TIM_Base_Stop_IT(&htim9);

  cs43l22_stop();
  HAL_GPIO_WritePin(Audio_RST_GPIO_Port, Audio_RST_Pin, GPIO_PIN_RESET); // codec in reset (lowest power)

  USBD_Stop(&hUsbDeviceFS);

  // The SysTick would wake the CPU up immediately, it has to be stopped
  HAL_SuspendTick();

  // Clear the wake-up flag, otherwise the CPU would not enter standby.
  // The wake-up pin (PA0, user button) is NOT enabled: only reset wakes up.
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
  HAL_PWR_EnterSTANDBYMode();

  // Never reached: the exit from standby is a reset
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
  ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

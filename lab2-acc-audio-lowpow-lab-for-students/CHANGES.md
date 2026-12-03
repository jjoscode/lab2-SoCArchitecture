# Lab 2 – list of modifications (with respect to the original commit)

| File | What changed |
|------|--------------|
| `platformio.ini` | `build_flags = -DHAL_TIM_MODULE_ENABLED`: the HAL timer module is commented out in `stm32f4xx_hal_conf.h`. Done here so it survives `stm32pio` regeneration. |
| `Inc/app_hw.h`, `Src/app_hw.c` (new) | LEDs init, user button PA0 as EXTI0 on **both** edges, TIM9 / TIM10 / TIM11 (10 kHz tick) and their IRQ handlers. Written by hand so CubeMX regeneration does not touch them. |
| `Src/main.c` | Flags/main loop (race-free, Appendix A), PWM, button stopwatch, accelerometer, audio from PWM frequency, all commands, stop and standby. All changes are inside `USER CODE` sections and marked with `Added:` / `Modified:`. |

## Timers
| Timer | Use | Config |
|-------|-----|--------|
| TIM10 | PWM on LED BLINK | 10 kHz tick, ARR rewritten each phase (ON time / OFF time) |
| TIM11 | accelerometer | ARR = 99 -> 10 ms |
| TIM9  | button stopwatch | started on press, stopped on release, overflows counted |

## LEDs
LED6 (blue) = LED BLINK, LED4 (green) = X, LED5 (red) = Y, LED3 (orange) = Z.

## Commands
`stop standby changefreq changedut pwmman ledpwm ledman ledon ledoff accon accoff mute unmute` plus `status` and `help`.

* PWM presets: 1 / 2 / 4 Hz (slow / medium / fast), duty 25 / 50 / 75 %.
* Audio frequency = 500 Hz x PWM frequency (1 Hz -> 500 Hz), limited to 100 Hz – 8 kHz.
* `pwmman`: hold the user button, the time it was held becomes the PWM **period** (0.0625 s – 5 s).

# Platform gaps: ADC layer, input capture, RTC, option bytes

Libraries in `src/core` (universal C, host-tested) and the STM32F4 / AT32F435 glue that
uses them. rusEFI files are named in each source header (reference commit 4185dc5).

## ADC layer (`ce_adc.c`, `tests/test_adc.c`)
rusEFI's `hw_layer/adc` structure without the RTOS and the driver classes:

- **Channel numbering** (`CE_ADC_*`, rusEFI `adc_channel_e`) and the **STM32 pin/channel map**
  (`ce_adc_stm32_index`, `_channel_at`, `_pin`, `_from_pin`): positions in the sequence of
  ADC1/2/3, the ADC3-only PF pins, pin to channel and back.
- **Slow sample buffer** reader (`ce_adc_slow_read`) and **slow averaging**
  (`ce_adc_slow_average`, rusEFI `readBatch`: `CE_ADC_SLOW_OVERSAMPLE` = 8 DMA rows of
  16 or 32 channels averaged, sum / 8 truncated; not yet wired into the engine, which goes
  with the page-2 integration), **completion callbacks**, the **shared
  sampler** (a slow DMA batch that a real-time consumer, the knock window, may preempt),
  the **off-chip ADC registry** (`ce_adc_off`: eight channels, chips are a read callback).
- **Voltages** (`ce_adc_hub`, `ce_adc_raw_volts`, `ce_adc_scaled_volts`): `adcVcc`, the
  input divider, the board's analog-health hook.
- **Subscriptions with filters** (`ce_adc_subscribe`, `ce_adc_subs_update`): one entry per
  sensor, a second-order low-pass each (`ce_biquad`, rusEFI `Biquad::configureLowpass`, Q 0.54, 500 Hz
  sampling), primed on the first sample, divider defaulting to the tune's.
- **MCU temperature, Vref, Vbat** (`ce_adc_mcu`): the 4-sample averages and formulas of
  `stm32_adc_v2.cpp`; the F4 platform scans temperature (IN16, IN18 on the F42x/F43x) and
  VREFINT (IN17) after the board's inputs when `BOARD_ADC_MCU 1` (default 0:
  the channels `internalMcuTemperature` and `internalVref` then read 0; the scan grows from about 74 us to about 121 us at 21 MHz;
  read with `hw_adc_mcu()`); Vbat is not
  scanned (it shares IN18 with the temperature sensor on the F42x/F43x).

The engine still reads the ten `CE_AN_*` inputs from its own scan (`hw_adc`); moving the
sensors onto subscriptions is the integration step that goes with the second tune page.

## Timer input capture for crank and cam (`ce_icu.c`, `src/plat/*/icu.c`)
`BOARD_TRIG_ICU 1` in a board header makes the crank and cam edges time-stamped by a timer
channel in hardware (both edges, CCxP and CCxNP) instead of by the EXTI interrupt handler's
`TIM2_CNT` read. A pin with no free timer channel stays on EXTI (`ce_tin_choose`).
`ce_icu_alloc` has rusEFI's pin to timer channel table (`stm32_icu.cpp`) and hands out
free channels; TIM2 channels 1 to 3 are the output queue, the aux PWM and the Lua slice's alarm and
are never given out. The timestamp is `now - ((TIMx_CNT - CCR) mod 2^bits)` with `now` (TIM2) and
`TIMx_CNT` read together, so the capture timer need not be in phase with TIM2 and 16-bit
timers work as long as the interrupt is served within about 32 ms: an age above half the
counter range (`width_mask / 2`) cannot be told from a counter that wrapped the other way and
is counted as 0 (`ce_icu_stamp`). rusEFI at 4185dc5 has no ICU trigger input, only EXTI, ADC
and comparator. No board enables it today; the f407-discovery is the intended first hardware
target, and Proteus could (PC6 is TIM3_CH1, PE11 TIM1_CH2). The level is the pin's at
interrupt time, as on EXTI.

Ordering: the order of the timestamps reaching the engine, and the cam-first tie rule, are
guaranteed only when both inputs are captured by the same timer. With one input on EXTI, or
with both on capture but on different timers (each has its own interrupt, e.g. TIM3 and
TIM1_CC for the Proteus pins, and at equal priority the NVIC serves TIM1_CC first), a cam
stamp can reach the engine before an older crank stamp. Pick pins on one timer where the
board allows.

## Real-time clock (`ce_rtc.c`, `hwx.c`)
`hw_rtc_init/get/set` on the RTC (STM32F4) or ERTC (AT32F435) with the LSI/LICK as source
(the LSE pins are outputs on some boards). `ce_rtc` has the calendar arithmetic
(`dateTimeToEpochTime`, the inverse, weekday, validity), the BCD register coding, the
prescaler search for any 1..32768 x 1..128 clock, rusEFI's `dateToStringShort`
("YYMMDD_HHMMSS", valid for 2016..2030), the console date text, `date_set`'s ISO parser, and
the backup register layout of `backup_ram.cpp`. The clock is set with the `Z` command pair `CE_CMD_RTC_HI` / `CE_CMD_RTC_LO`: bytes
`'Z' 0x01 0x00 hi16` then `'Z' 0x01 0x01 lo16` (upper then lower 16 bits of the Unix time).
TunerStudio's ini sends only fixed byte strings, so today only a custom client can set it.
The clock is the output channel `rtcUnixEpochTime` (rusEFI's name, so it is in the log too), read ten
times a second; a clock that was never set counts from 1980, as in rusEFI. Log file names and FAT
dates do not use it yet.
The date is lost with the supply; a reset RTC reads 1980-01-01, which `hw_rtc_get`
reports as "not set".

## Option bytes (`ce_opt.c`, STM32F4 `hwx.c`)
`BOARD_BOR_LEVEL` (0..3, `CE_BOR_*`) programs the brown-out level once at start-up,
as rusEFI's `BOR_Set(BOR_Level_1)` does; by default cefi leaves the option bytes alone. `CE_SYS_WRP_REMOVE`
(TunerStudio `Z` `CE_CMD_SYS` 18, engine stopped) is rusEFI's `remove_wrp`. Only byte 0 of
`FLASH_OPTCR` (BOR) or the nWRP halfwords are written, as ST's HAL does, so RDP is never
touched. The new level is active after the next reset. Programming runs with the watchdog
stretched to 8 s (`hw_wdg_long`), as the tune sector erase does. Deviation: rusEFI always sets
BOR level 1, cefi only when the board asks. None of it is tested on hardware.

## Tune fields
None added. rusEFI's `adcVcc` and `analogInputDividerCoefficient` are the tune's `vref` and `an_div`
(page 1), which the sensor layer already uses; an `ce_adc_hub` takes its two numbers from them.
`triggerInputPins` and `camInputs` are the board's (`PIN_CRANK`, `PIN_CAM` to `PIN_CAM4`, `BOARD_TRIG_ICU` in
`board.h`): the input conditioning is on fixed pins. The sensors' channels and cutoffs are the sensor area's.

# STM32H7 platform

`src/plat/stm32h7/` runs the engine core on an STM32H743 (Cortex-M7, 2 MB flash, 1 MB
RAM) or an STM32H723 (1 MB flash, see "STM32H723"). It mirrors `src/plat/stm32f4/`: the same `hw.h` interface, the same `board.h`
contract (`board_cfg.h`), the same structure of files. A board selects it with a file
`src/boards/<name>/plat` containing `stm32h7` (and `h723` on a second line for the H723);
`BOARD=proteus-h7 ./build.sh fw` builds the reference board, `atlas` and `uaefi-h7` are the
other two (docs/BOARDS.md). **Nothing here has run on a chip yet** (see Verification).

The registers are cefi's own (`stm32h7.h`, from ST RM0433); no ChibiOS or HAL is built.
rusEFI's `firmware/hw_layer/ports/stm32/stm32h7` is not in the checkout the port reads
(rusEFI 4185dc5: `rusefi.mk` names it but only `config/stm32h7ems/efifeatures.h` exists),
so the values come from ChibiOS's STM32H7xx port, which rusEFI builds with
(`hal_lld.c` clock set-up, `LLD/ADCv4`, `FDCANv2`, `OTGv1`), and from rusEFI's H7 board
files (uaEFI H723, Atlas). Where a register or bit is written by number it is checked
against ST's CMSIS `stm32h743xx.h` by `tools/stm32h7_regcheck.c` (static assertions, run
by hand with a rusEFI checkout; the command is in the file).

## What is where

| | F4 | H7 |
|---|---|---|
| Core | 168 MHz Cortex-M4F | 400 MHz Cortex-M7 (VOS1, LDO), HCLK 200, APB 100, timers 200 MHz |
| Code | flash, 1 MB part: sectors 0-10 | flash bank 1 (first 1 MB) |
| Variables, stack | SRAM | DTCM (128 KB, zero wait states, uncached, no DMA) |
| DMA buffers | SRAM | first 32 KB of SRAM1 (`.dma`), MPU region non-cacheable |
| Caches | ART accelerator | I- and D-cache on; D-cache invalidated over the tune sector after a burn |
| Tune | sector 11, 128 KB, stalls the CPU while erasing | last sector of bank 2 (0x081E0000), no stall: code runs from bank 1 |
| Clock | HSE measured on TIM11 (HSE/RTCPRE) | HSE measured on TIM17 (TI1SEL = HSE 1 MHz clock) against the 64 MHz HSI; PLL1 800 MHz VCO /2 (wide range); PLL3 for 48 MHz USB (VCO 48 x Q, medium range when <= 420 MHz, as ChibiOS); references of 2..16 MHz nearest 5 MHz; either falls back to HSI. A PLL that does not lock leaves the core on the HSI and sets `CE_ST_HSE_FAIL` |
| D2 SRAM | - | SRAM1..3 clocks enabled in `Reset_Handler` before the `.dma` zeroing (RCC_AHB2ENR bits 29..31), as ChibiOS and ST's SystemInit |
| ADC | ADC1 12 bit, 21 MHz, DMA2 S0 | ADCv4 12 bit, 16 MHz, linearity-calibrated, DMA2 S0 via DMAMUX1; channels are the H7's INPn numbers |
| Knock | ADC3 + DMA2 S1, 218.75 kHz | ADC3 + DMA2 S1 via DMAMUX1, 225.35 kHz nominal, half of that on revision V silicon (DBGMCU_IDC REV_ID 0x2003, as rusEFI's `KNOCK_SAMPLE_RATE / (isStm32H7revisionV() ? 2 : 1)`); the rate is also measured for each window (samples over the microseconds it was open) and used when within 25 % of nominal |
| CAN | bxCAN | FDCAN, classic frames, 500 kbit/s from an 80 MHz kernel clock (PLL1_Q); bit timing is rusEFI's NBTP word for 33.3k, 50k, 83.3k, 100k, 125k, 250k, 500k, 666k and 1M, a search for other rates; the clock calibration unit is left at reset as ChibiOS does |
| SD | SPI v1 | SPI v2: one frame per transaction, 20 MHz |
| USB | OTG FS at 0x50000000 | USB2 OTG FS at 0x40080000, same core; GCCFG without VBUS sense, B-session forced valid |
| DFU | ROM at 0x1FFF0000 | ROM at 0x1FF09800; the USB OTG clocks are switched off before the reset, as rusEFI's `rebootNow` (the ROM DFU does not enumerate otherwise) |

## Flash tune storage

The H7 flash is programmed in 256-bit words, each once: the ECC covers the whole word.
The F4's record format (magic, length, page, CRC-32) is kept, padded to whole 32-byte
words and written in one pass (`src/core/ce_flash256.c`, universal C, tested on the host
against a flash model that fails on a second program of a word, on a power failure at
every word of a save, and on reading a half-programmed word). Its magic is not written
last as on the F4 (a word cannot be programmed twice).

A record cut short by a power failure takes one of two forms. If the cut falls between
words, the record is short and its CRC fails: the scan skips it and the previous record
stays the tune. If it falls inside a word, that word is half programmed: on the chip it
fails its ECC and **faults when read**, which resets the CPU (`Default_Handler`). The
scan keeps a guard in no-init RAM, kept over a software reset: while it reads flash, the
address of the slot it is reading. At the next start `ce_f256_boot` finds the guard set,
tries once more (the reset might have had another cause), and if the same slot kills the
CPU again, it reads the last valid record **before** that slot, erases the sector and
writes that record back: the previous tune survives (two extra resets at boot, a second
or so plus the erase). Only if the torn slot has no valid record before it does the board
boot on the defaults. The guard covers flash reads only, not the erase or programming. A
power failure between the erase and the end of the rewrite loses the tune, as on the F4
for a full sector.

The H7 RAMs carry ECC and are not initialised by hardware, so the no-init words (the
guard, the DFU request) are read only if the reset was not a power-on or brown-out one
(RCC_RSR, read and cleared at every start); at the first start they are written first.

As rusEFI's `flash_int.cpp` does (`intFlashSetPVD`, `intFlashGetPVDStatus`), the
programmable voltage detector is armed (PLS level 5) and the supply is checked before the
erase and before every flash word: at low voltage the burn fails and nothing more is
written.

## STM32H723

A board whose `plat` file has `h723` on its second line is built with `-DSTM32H723xx` and
`stm32h723.ld` (uaEFI H7, rusEFI's `hellen/uaefi/board.mk`, linker script
`STM32H723xG_ITCM64k_AXI_NC.ld`). What differs from the H743, from RM0468 and ST's
`stm32h723xx.h` (checked by `tools/stm32h723_regcheck.c`, command in the file):

| | H743 | H723 |
|---|---|---|
| Flash | two banks of 8 x 128 KB | one bank, 1 MB: the tune is sector 7 (0x080E0000), the code gets 896 KB (the linker asserts it) |
| Burn | bank 2 is erased while bank 1 runs | **the CPU stalls for the erase** (engine interrupts too), as on the F4: burn with the engine stopped; the IWDG is stretched to 8 s around the erase (hw_wdg_long) when it is running (not for the boot-time recovery erase, before the watchdog starts); fl_wait times out at 7 s |
| USB | OTG_FS (USB2) at 0x40080000, AHB1ENR bit 27 | the one OTG, OTG_HS1, at 0x40040000, AHB1ENR bit 25, used with its full-speed PHY on PA11/PA12 (same registers) |
| D2 SRAM | SRAM1..3 (clock bits 29..31) | SRAM1 + SRAM2 (bits 29, 30), still the 32 KB DMA window at 0x30000000 |
| ADC3 | knock input | another peripheral, no driver: **no knock** (a board that names PIN_KNOCK is refused at build time). rusEFI has no H723 knock either |
| Crystal | measured against the HSI | a board can fix it (`BOARD_HSE_FIXED`): uaEFI's 20 MHz is not measured, as rusEFI's `ENABLE_AUTO_DETECT_HSE=FALSE` |
| DFU | ROM at 0x1FF09800 | the same address is used; **not checked** (not in the rusEFI checkout), a wrong one resets the CPU |
| Revision V knock rate | as rusEFI | not applicable (no knock) |

Clock, ADC1/2, FDCAN1/2, SPI1..3, TIM2/TIM17, DMA2/DMAMUX1 and the GPIO registers are the
H743's. Not used: the H723's VOS0 (550 MHz) and SMPS, ITCM code, FDCAN3 (listed as wiring data
only).

## Verification

QEMU has no STM32H7 machine (`qemu-system-arm -machine help` lists only the F4-class
`netduinoplus2`/`olimex-stm32-h405` and the generic MPS2 boards), so the platform
code cannot run. What is checked instead:

- the firmware builds with `arm-none-eabi-gcc` for the Cortex-M7 (`-mcpu=cortex-m7
  -mfpu=fpv5-sp-d16 -mfloat-abi=hard`: single precision only, no double instruction in the
  image), every warning an error; the linker script asserts the code fits bank 1 and the
  stack space;
- `./build.sh armtest7` runs the whole test suite on QEMU's Cortex-M7 (`mps2-an500`) and
  its digest must equal the host's: the core on the M7 core and FPv5, not the peripherals;
- `tools/stm32h7_regcheck.c` checks every register address, IRQ number and bit position
  against ST's CMSIS header;
- `tests/test_h7.c` tests the PLL arithmetic, the FDCAN bit timing (against rusEFI's own
  H7 constants) and message elements, and the flash tune store; `tests/test_board_proteus_h7.c`
  checks the board header, including that every ADC channel number is the pin the F4
  header uses for the same function.

Not verifiable without hardware, and so the first things to try on a board: the HSE
measurement (TIM17 input selection; on a wrong guess the board's `BOARD_HSE_HZ` is used),
ADC calibration and sample timing, the SPI v2 byte transactions with a real card, FDCAN
on a bus, USB enumeration (VBUS-less set-up), the ROM-bootloader jump, the flash
program/erase sequence and the cache and MPU set-up.

## Limits

STM32H743 and H723 only; LDO supply (not the SMPS option); no ITCM code, no I2C, ICU, hardware PWM, backup SRAM or
option bytes (as on the F4 platform).

# STM32H7 platform

`src/plat/stm32h7/` runs the engine core on an STM32H743 (Cortex-M7, 2 MB flash, 1 MB
RAM) or an STM32H723 (1 MB flash, see "STM32H723"). It mirrors `src/plat/stm32f4/`: the same `hw.h` interface (the main
loop, `src/plat/stm32common/main.c`, is shared), the same `board.h` contract (`board_cfg.h`), the same structure of files. A board selects it with a file
`src/boards/<name>/plat` containing `stm32h7` (and `h723` on a second line for the H723);
`BOARD=proteus-h7 ./build.sh fw` builds the reference board, `atlas`, `hellen81` and `uaefi-h7`
are the others (docs/BOARDS.md). **Nothing here has run on a chip yet** (see Verification).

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
| Code | flash, 1 MB part: sectors 0-9 | flash bank 1 (first 1 MB) |
| CPU-only objects (`CE_RAM_CPU`: the tune, the engine, the Lua runtime) | CCM (64 KB) | DTCM (128 KB, zero wait states, uncached, no DMA) |
| Stack | top of the SRAM, 12 KB reserve | top of the DTCM, 16 KB reserve; the MPU guard 4 KB below it |
| Other variables | SRAM | AXI SRAM (512 KB, cached: CPU only) |
| DMA buffers (`CE_RAM_DMA`: ADC, knock, the big buffer) | SRAM | first 32 KB of SRAM1 (`.dma`), MPU region non-cacheable |
| Lua heap | what is left of SRAM and CCM | what is left of AXI SRAM and DTCM |
| No-init words | in the SRAM after `.bss` | the first 64 bytes of the DTCM, the same place in every build |
| Caches | ART accelerator | I- and D-cache on; D-cache invalidated over the tune sectors after an erase and a burn; the backup SRAM (fault record) non-cacheable by MPU region 1 |
| Tune | sectors 10 and 11, 128 KB each, A/B; an erase stalls the CPU | sectors 6 and 7 of bank 2 (0x081C0000, 0x081E0000), A/B, no stall: code runs from bank 1 |
| Clock | HSE measured on TIM11 (HSE/RTCPRE) | HSE measured on TIM17 (TI1SEL = HSE 1 MHz clock) against the 64 MHz HSI; PLL1 800 MHz VCO /2 (wide range); PLL3 for 48 MHz USB (VCO 48 x Q); references of 2..16 MHz nearest 5 MHz with the wide-range VCO, the medium-range one only for a 1..2 MHz reference (RM0433; ChibiOS picks by the VCO frequency alone); either falls back to HSI. PLL3 not locking costs only the USB; without PLL1 the core stays on the HSI and the microsecond timer is set for it. Both set `CE_ST_HSE_FAIL` |
| D2 SRAM | - | SRAM1..3 clocks enabled in `Reset_Handler` before the `.dma` zeroing (RCC_AHB2ENR bits 29..31), as ChibiOS and ST's SystemInit |
| ADC | ADC1 12 bit, 21 MHz, DMA2 S0 | ADCv4 12 bit, 16 MHz, 64.5 cycles a sample, linearity-calibrated, DMA2 S0 via DMAMUX1; channels are the H7's INPn numbers |
| MAP averaging samples (`hw_map_adc`) | each scan of the ten inputs, 13 kHz | each scan, 22 kHz (revision V silicon 11 kHz) |
| Knock | ADC3 + DMA2 S1, 218.75 kHz | ADC3 + DMA2 S1 via DMAMUX1, 225.35 kHz nominal, half of that on revision V silicon (DBGMCU_IDC REV_ID 0x2003, as rusEFI's `KNOCK_SAMPLE_RATE / (isStm32H7revisionV() ? 2 : 1)`); the rate is also measured for each window (samples over the microseconds it was open): it decides between the full and the half rate and refines it |
| CAN | bxCAN | FDCAN, classic frames, 80 MHz kernel clock (PLL1_Q); the tune's baud rate (`canBaudRate`) with rusEFI's NBTP word for each of the nine (33.3k, 50k, 83.3k, 100k, 125k, 250k, 500k, 666k and 1M), listen-only mode (`can1ListenMode`) is bus monitoring (CCCR.MON); the clock calibration unit is left at reset as ChibiOS does |
| SD | SPI v1 | SPI v2: one frame per transaction, 20 MHz |
| USB | OTG FS at 0x50000000 | USB2 OTG FS at 0x40080000, same core; GCCFG without VBUS sense, B-session forced valid |
| DFU | ROM at 0x1FFF0000 | ROM at 0x1FF09800; the USB OTG clocks are switched off before the reset, as rusEFI's `rebootNow` (the ROM DFU does not enumerate otherwise) |

## Flash tune storage

The H7 flash is programmed in 256-bit words, each once: the ECC covers the whole word. The tune
is in the same two-sector store as on the F4 (`src/core/ce_store.c`, docs/TUNE_LAYOUT.md), told
that its flash word is 32 bytes (`ce_store2_map.fw`): a record starts on a flash word and takes
whole ones (page 1 4128 bytes, a full page 2 26656), the sequence word has a flash word of its
own, and a record's first flash word, with its magic, is programmed last, as the magic is on the
F4. `tests/test_h7.c` runs it against a flash model that refuses a second program of a word, with
the power cut at every erase and word of a save.

A power cut **inside** a word's programming leaves a word that fails its ECC, and a read of it is a
bus fault. `flash.c` scans the store with data bus faults ignored (CCR.BFHFNMIGN under FAULTMASK):
the read returns garbage, no CRC accepts it, and the scan steps over it. Nothing is reset or
erased for it, and the tune before it stays. A word that looks blank but cannot be programmed (an
erase or a program cut short) makes the save fail there: the store then compacts into the other
sector, and a compaction is read back before the sequence word commits it.

The H7 RAMs carry ECC and are not initialised by hardware: `startup.c` clears the CPU-only
objects as well as `.bss`, and the no-init word (the DFU request) is read only if the reset was not
a power-on or brown-out one (RCC_RSR, read and cleared at every start, kept in the no-init word
`hw_reset_rsr` for the fault report). Behind the bootloader the no-init words are at the start of the
AXI SRAM and only written (docs/BOOTLOADER.md). The fault record (`fault.c`, as the F4's and the F7's)
is in the backup SRAM at `0x38800000`, kept by the backup regulator (PWR_CR2.BREN); if the regulator
was off at the start the record is cleared before it is read, as its ECC is then not valid. The backup
SRAM lies in the Cortex-M7's SRAM region, which the default memory map makes write-back cached, and the
D-cache is on: `startup.c` gives it MPU region 1 (4 KB, normal memory, not cached, no execute), so the
boot count, the reboot reason and the first-start clearing reach the SRAM directly (and no line fill
reads a word never written). The hard fault handler runs with the MPU off (HFNMIENA 0), in the cached
default map, so `hw_fault_c` cleans the record's cache lines (DCCMVAC) before SYSRESETREQ, as
`hw_fault_note_reboot` does before a commanded reset; a fault switches off only the stack guard
(region 7), never the whole MPU.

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
| Flash | two banks of 8 x 128 KB | one bank, 1 MB: the tune is in sectors 6 and 7 (0x080C0000, 0x080E0000), the code gets 768 KB |
| Burn | bank 2 is erased while bank 1 runs | **the CPU stalls for the erase** (engine interrupts too), as on the F4: burn with the engine stopped; the IWDG is stretched to 8 s around the erase (hw_wdg_long); fl_wait times out at 7 s |
| USB | OTG_FS (USB2) at 0x40080000, AHB1ENR bit 27 | the one OTG, OTG_HS1, at 0x40040000, AHB1ENR bit 25, used with its full-speed PHY on PA11/PA12 (same registers) |
| AXI SRAM | 512 KB | 320 KB |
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
  core, the Lua runtime or the platform), every warning an error; the linker script checks that the code fits, the stack
  reserve and the least Lua heap, and the budget link (docs/TUNE_LAYOUT.md, "RAM") does it again with the RAM of what is
  not merged yet and the tune grown to this platform's cap of 24576 bytes;
- `./build.sh armtest7` runs the whole test suite on QEMU's Cortex-M7 (`mps2-an500`) and
  its digest must equal the host's: the core on the M7 core and FPv5, not the peripherals;
- `tools/stm32h7_regcheck.c` checks every register address, IRQ number and bit position
  against ST's CMSIS header;
- `tests/test_h7.c` tests the PLL arithmetic, the FDCAN bit timing (against rusEFI's own
  H7 constants) and message elements, and the tune store in 256-bit flash words; `tests/test_board_proteus_h7.c`
  checks the board header, including that every ADC channel number is the pin the F4
  header uses for the same function.

Not verifiable without hardware, and so the first things to try on a board: the HSE
measurement (TIM17 input selection; on a wrong guess the board's `BOARD_HSE_HZ` is used),
ADC calibration and sample timing, the SPI v2 byte transactions with a real card, FDCAN
on a bus, USB enumeration (VBUS-less set-up), the ROM-bootloader jump, the flash
program/erase sequence, the scan over a torn flash word (the ignored bus fault), and the cache and
MPU set-up. On packages that bond only the PC2_C / PC3_C (and PA0_C / PA1_C) pads, the ADC inputs
cefi reads as PC2 and PC3 depend on the analog switches of SYSCFG_PMCR (PC2SO, PC3SO, PA0SO, PA1SO)
being closed; neither rusEFI nor ChibiOS touches that register, nor does cefi.

## Limits

STM32H743 and H723 only; LDO supply (not the SMPS option); no ITCM code, no I2C, ICU, hardware PWM or
option bytes (as on the F4 platform).

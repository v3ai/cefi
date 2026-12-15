# Bootloader and updates

cefi can run behind a small bootloader that speaks the OpenBLT protocol, the same one rusEFI
uses. The host tools of OpenBLT (BootCommander, MicroBoot, libopenblt) and rusEFI's console
program the firmware through it, over USB or CAN. **It is optional**: a normal build
(`./build.sh fw`) is the whole flash from `0x08000000`, as before, and flashes with DFU or an
ST-Link.

## What is where

| Part | Where | rusEFI source |
|---|---|---|
| OpenBLT target protocol (XCP slave), flash write buffering, image check, shared RAM parameters, boot decision, CAN and serial framing | `src/core/ce_blt.c` | `hw_layer/openblt/*`, `bootloader/*`, OpenBLT `xcp.c` |
| The bootloader for the STM32F405/407: start-up, USB, CAN, flash, jump | `src/plat/blt/` | `bootloader/bootloader_main.cpp`, `openblt_chibios/*` |
| Reboot into it (TunerStudio button, CAN CONNECT, query) | `src/plat/stm32common/main.c`, `ce_ts.c` | `can_rx.cpp`, `tunerstudio.cpp`, `stm32_common.cpp` |
| Image signing | `tools/bltsum.c` | `hex2dfu -c` |
| TunerStudio over CAN (ISO-TP) | `src/core/ce_tscan.c` | `console/binary/serial_can.cpp`, `isotp.cpp`, `ts_can_channel.cpp` |
| Wideband controller update over CAN | `src/core/ce_wbc.c` | `controllers/can/rusefi_wideband.cpp` |

## Flash and RAM layout

```
0x08000000  bootloader, 32 KB (sectors 0, 1)
0x08008000  application: vector table (reset vector, ...), word at +0x1C = CRC-32, +0x20 = size
            (the CRC covers the whole image except the CRC word itself, as rusEFI's
            FlashVerifyChecksum and hex2dfu -c do; checked against hex2dfu's output)
0x080C0000  the tune (sectors 10 and 11, two copies), not touched by the bootloader
0x20000000  16 bytes shared between the two (the bootloader's request flags, reset counters)
0x20000010  RAM of the application
```

`BLT=1 ./build.sh fw` links the application at `0x08008000` and signs the binary; `./build.sh
blt` builds the bootloader for the board (`BOARD=...`), the application behind it and one image
with both (`build/fw/<board>-blt/cefi_full.bin`) for the first flash through DFU:
`dfu-util -a 0 -s 0x08000000 -D cefi_full.bin`. After that, updates go through the bootloader.

## What the bootloader does at reset

1. Reads the reset cause. Watchdog and software resets are counted in the shared RAM; more than
   10 watchdog or 15 software resets in a row (the application crashing in a loop) keep the
   bootloader running so the application can be replaced. The application clears the counters after
   3 s of running. Any other reset (power, pin) clears them. The chip's reset flags are left for the
   application, which reads them for its fault report and clears them at its start; once the bootloader
   stays (a request, a loop, a host connected, no valid image) it clears them itself, so that a
   press of the reset pin is not taken for one more watchdog reset.
2. Stays if the application asked for it (shared byte 0 = 1; the request is cleared).
3. Otherwise waits 200 ms for a host to connect (CAN CONNECT, or `FF` in a serial packet). Without
   one, it checks the application image and jumps to it. A host that connected keeps the
   bootloader until `PROGRAM_RESET`. An image that is blank or fails its CRC is never started.
4. If the application asked for the ST ROM bootloader (shared byte 3 = 1), it jumps there first.

LEDs blink as in rusEFI (red constant after a watchdog reset; twice as slow once the 200 ms are
over).

## Transports

- **CAN**: 500 kbit/s on the board's CAN pins (`BOARD_CAN`, `PIN_CAN_RX/TX`). Host to target
  extended id `0x10667`, target to host `0x107E1`, 8 data bytes (rusEFI's `efi_blt_ids.h`).
- **USB**: the bootloader enumerates as a virtual serial port ("cefi bootloader"); every XCP packet
  is sent as `[length][bytes]`, up to 240 bytes (OpenBLT's RS232 interface, which is what
  rusEFI's bootloader uses over USB).

The firmware (built with `BLT=1`) answers the TunerStudio query `L` with 1 (OpenBLT; a normal build
answers 0), reboots into the bootloader on the TunerStudio button "Reboot into the OpenBLT
bootloader" (`Z 5 16`) when the engine is stopped, and does the same when it receives OpenBLT's
CAN CONNECT (`FF 00` on `0x10667`, rusEFI's `isOpenBltCanFrame`) with the engine stopped.

## Programming session as BootCommander does it

`CONNECT` (`FF 00`) -> `GET_STATUS` -> `PROGRAM_START` -> `SET_MTA` + `PROGRAM_CLEAR` (erase) ->
`SET_MTA` + `PROGRAM` / `PROGRAM_MAX` packets -> `PROGRAM` with length 0 -> `PROGRAM_RESET`.
`tests/test_blt.c` replays exactly this over both transports against a simulated flash and checks
the bytes of every answer. Erase and write are refused below `0x08008000` (the bootloader) and from
`0x080C0000` (the tune's two sectors); writes are buffered into whole flash words and read back; a failed write
stays failed until the next `CONNECT`.

## Wideband controller update over CAN

`Z 5 17` (button "Update the wideband controllers over CAN") sends the image given with
`WBO_CAN_IMAGE=<file> ./build.sh fw` to rusEFI's wideband controller through its own CAN
bootloader (enter twice, erase, 8 bytes per frame with an acknowledge each, reboot). The progress
and result show in the output channel `canReWidebandCmdStatus` (rusEFI's: 1 done, 2 busy, 3 failed). The UART
flasher for the on-board F103 (`ce_wbf.c`) is unchanged.

## TunerStudio over CAN

`BOARD_TS_CAN 1` in the board header carries the TunerStudio protocol over ISO-TP on CAN: host to
ECU `0x710`, ECU to host `0x720`, with the ECU announcing the ids on `0x770017` every 250 ms. It
runs next to the USB port, on the same tune.

## Limits

Seed/key protection and memory upload are off, as in rusEFI's build. The STM32F7, STM32H7 and AT32F435
bootloaders are in `src/plat/blt/{f7,h7,at32}` (next section); the F4 one is `src/plat/blt/main.c`.

## The other MCUs (STM32F7, STM32H7, AT32F435)

The bootloader files of these MCUs are written against the platform directories
`src/plat/stm32f7`, `src/plat/stm32h7` and `src/plat/at32f435`. The STM32F7 platform has taken
them (the list below, done): `BOARD=<an F7 board> ./build.sh blt` builds the bootloader
(`build/fw/blt-<board>/blt.bin`, about 12 KB of its 32), the application behind it (flash at
`0x08008000`) and the full image, and `./build.sh all` builds it for the Proteus F7. The STM32H7
platform has taken them as well (about 14 KB of its 128, the application at `0x08020000`; `./build.sh all`
builds it for the Proteus H7). The AT32F435 platform has taken them too (step 11c integration: the
application at `0x08008000`, `BOARD=at_start_f435 ./build.sh blt`; `./build.sh all` builds it for the
AT-START-F435). What is shared and tested on the host:

| Part | Where |
|---|---|
| Flash geometry per MCU as data: sector maps, bootloader size, application start and end (the tune), programming unit, RAM for the stack check, VTOR alignment | `src/core/ce_bltgeom.[ch]` |
| The flash operations behind the protocol for any MCU (range limits, erase only what is not blank, read-back, watchdog, vector table check, the jump) | `src/core/ce_bltflash.[ch]` |
| Tests: geometry tables, the update protocol over CAN and USB against a flash model of each MCU, protection of the bootloader and the tune, rusEFI's H743 layout checks | `tests/test_bltmcu.c` |

Flash layout (rusEFI: `FlashGetUserProgOffset()`, `STM32F4.ld`, `STM32F7.ld`; the AT32 has no
rusEFI bootloader and takes the F4/F7 layout):

| MCU | Bootloader | Application | Tune (not touched) | Flash unit | Sectors |
|---|---|---|---|---|---|
| STM32F7 | 32 KB: `0x08000000` | `0x08008000` | the last two sectors (from `0x08080000` on 1 MB single bank, `0x08180000` on 2 MB, 256 KB each; on dual bank from `0x080C0000` / `0x081C0000`, 128 KB each) | 4 bytes | single bank: 4 x 32 KB, 128 KB, 256 KB; dual bank (F76x/F77x, nDBANK cleared): two banks of 4 x 16 KB, 64 KB, 128 KB, bank 2 numbered `0x10 \| n` |
| STM32H7 (H743) | 128 KB (sector 0): `0x08000000` | `0x08020000` | the last two sectors: 6 and 7 of bank 2, `0x081C0000` | 32 bytes (256-bit flash word, ECC) | two banks of 8 x 128 KB, bank relative numbers; 1 MB parts one bank |
| AT32F435/437 | 32 KB | `0x08008000` | the last 128 KB | 4 bytes | 4 KB sectors (2 KB on the 256 KB and 1024 KB parts), bank 2 from 2048 KB (4032 KB part) / 512 KB (1024 KB part) |

Per MCU, `src/plat/blt/<mcu>/`:

- `flash.c`: erase, program and the geometry of the device read from its registers (the
  `ce_bltf_ops` of `ce_bltflash.h`);
- `blt_mcu.c`: reset cause, timer, watchdog, the jump to the application (clocks, peripherals
  and, on the H7, the caches and the MPU back to the reset state; VTOR; MSP), the ROM
  bootloader (DFU) hand-over (not on the AT32), the CAN bit timing and pins;
- `blt.ld`: the bootloader's linker script;
- `h7/blt_fdcan.c`; `../blt_bxcan.c` for the F7 and AT32: polled CAN.

Shared: `blt_loop.c` (the main loop, with the same behaviour as the F4's `main.c`),
`blt_port.h` (what a port provides), `blt_gpio.h`, `blt_shared.[ch]` (the RAM parameters, and
`blt_app_request()` for the application's reboot request).

What the integrator changes in each platform directory when it takes these files:

1. `startup.c`: `SCB_VTOR = (uint32_t)(uintptr_t)&_isr_vector;` instead of `0x08000000u`
   (and `_isr_vector` in the `extern` list), as the F4's `startup.c` does.
2. The application linker script, as `stm32f405vg.ld` has it, without effect when `HAS_BOOTLOADER`
   is not defined: `flash_off = DEFINED(HAS_BOOTLOADER) ? 32K : 0` (128K on the H7) added to the
   origin of FLASH and taken off its length; a region `SHARED` of 32 bytes at the start of the data
   RAM (0x20020000 on the F76x, 0x20010000 on the F74x, 0x20000000 on the H7 and AT32), the RAM
   region starting after it; `_isr_vector = .;` in `.isr_vector`; `.shared (NOLOAD)` into SHARED,
   before the section that sets `end`. A `.noinit` that has to survive a pass through the bootloader
   must start 16 KB or more above the start of the RAM and end 4 KB below `_estack` (the
   bootloader's data and stack; its linker script asserts its side).
3. `hw_reboot()` in the application: with `CE_BLT_APP` call `blt_app_request(boot, dfu)`
   before the reset (as the F4's `periph.c`), and `blt_app_ok()` after 3 s of running (as the
   F4's `main.c`); the CAN receive path drops remote frames and the main loop reboots into the
   bootloader on `ce_blt_can_is_connect()` and on `CE_SYS_BLT`, as in the F4's `main.c`.
4. `build.sh`: the `blt` and `fw` commands with the platform's directory, the CPU flags and
   `-DCE_BLT_APP=1 -Wl,--defsym=HAS_BOOTLOADER=1`, the bootloader linked from `startup.c`, `clock.c`,
   `usb.c`, `blt_loop.c`, `blt_shared.c`, `<mcu>/blt_mcu.c`, `<mcu>/flash.c` (and the CAN file),
   `-I src/plat/blt -I src/plat/blt/<mcu>`.
5. The application base in `tools/bltsum.c` and the hex address in `build.sh` (0x08020000 on the H7).

6. The reset flags (`RCC_CSR`, on the H7 `RCC_RSR`): the bootloader leaves them set when it starts the
   application and clears them only when it stays (`blt_mcu_reset_flags_clear()`). The application has
   to read and clear them at every start, as the F4's `hw_fault_init()` does. Without that a watchdog flag
   stays set for good: every later reset counts as a watchdog reset and after ten of them the
   bootloader stays. On the H7 the platform's `hw_dfu_check()` already clears them; it has to hand the
   value on to the fault report.

On the STM32F7 (`src/plat/stm32f7`): 1. `startup.c` sets VTOR from `_isr_vector`; 2. `stm32f767.ld` and
`stm32f746.ld` have the glue (with `BLT_SIZE` to override the 32 KB, as rusEFI's `STM32F7.ld`) and assert that
`.noinit` stays 16 KB above the start of SRAM1 and 4 KB below the bootloader's stack top; 3. `periph.c`'s
`hw_reboot()` calls `blt_app_request()`, the shared `src/plat/stm32common/main.c` does the rest, and
`shared.h` is `blt_shared.h`; 4. `build.sh blt` takes `src/plat/blt/f7` for a board whose `plat` file names
`stm32f7` (`f746` on its second line: `-DSTM32F746xx` and the F746 layout); 5. the application base is the
F4's `0x08008000`, so `tools/bltsum.c` and `build.sh` need nothing; 6. `fault.c` reads and clears
`RCC_CSR` as the F4's does. `f7/blt_mcu.c` gives `usb.c` its microsecond clock (`hw_us`, TIM2) as the H7's does.
Its DFU hand-over (`hw_dfu_check()`, from `Reset_Handler` when the application asked for DFU) writes
`SCB_VTOR = 0x1FF00000` (then dsb, isb) before it loads the ROM's stack pointer, as rusEFI's
`stm32f7/dfu_init.h` and the platform's own `periph.c` do: the VTOR at reset is BOOT_ADD0's, which is the
bootloader's table, and the ROM's USB interrupts would end in its `Default_Handler`. `build.sh` checks it in the
disassembly of both images (`dfuvtor`, from `f7check` and `blt`).

On the STM32H7 (`src/plat/stm32h7`, H743 boards): 1. `startup.c` sets VTOR from `_isr_vector`; 2.
`stm32h743.ld` (and `stm32h723.ld`, though there is no H723 bootloader: `src/plat/blt/h7` has the H743's
flash, and `build.sh blt` refuses an H723 board) have the glue with 128 KB (`BLT_SIZE` overrides it),
`.shared` the first 32 bytes of the DTCM. The 64 no-init bytes (the DFU request and the reset flags) are
the first 64 bytes of the DTCM in an image without the bootloader, as before, and move to the start of
the AXI SRAM (`0x24000000`) behind it: the bootloader uses only the DTCM and SRAM1, so nothing it does
reaches them (the script asserts the address); 3. `periph.c`'s `hw_reboot()` calls `blt_app_request()`,
`main.c` is the shared one, `shared.h` is `blt_shared.h`; 4. `build.sh blt` takes `src/plat/blt/h7` (with
`blt_fdcan.c` and the core's `ce_h7.c`) for a board whose `plat` file names `stm32h7`, pads the bootloader to
128 KB and puts the application at `0x08020000`; 5. `build.sh` sets the hex address `0x08020000` (`BLTBASE`),
and `tools/bltsum.c` checks an image from its first byte, so it needs no base; 6. the H7's RAMs have ECC and are not cleared by a reset: `hw_dfu_check()` reads and
clears `RCC_RSR` at every start and keeps it in a no-init word, `hw_reset_rsr`, that `fault.c` maps onto the
F4's `RCC_CSR` bits for the reset cause. Behind the bootloader `hw_dfu_check()` only writes the DFU word
(the bootloader does the DFU hand-over), so the application never reads a no-init word that a power-on left
unwritten. The bootloader's own DFU hand-over (`h7/blt_mcu.c`) and the image's without it write
`SCB_VTOR = 0x1FF09800` before the jump, as the F7's do, and `build.sh` checks both (`dfuvtor`). FDCAN
drops remote frames in its global filter (GFC), so the receive path needs no test for them.

Differences between the MCUs the host tests cannot show, and that were not run on hardware:
the H7 programs a flash word of 256 bits exactly once (the protocol layer buffers the host's
packets into whole words, `ce_blt_nvm_*`); the F7's ART cache is flushed after every erase and
program; the H7's data cache is invalidated over what was erased or programmed; the H7
bootloader never clears a power-on reset flag, also when it stays: the application's own start-up check needs it.

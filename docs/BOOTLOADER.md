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
| Reboot into it (TunerStudio button, CAN CONNECT, query) | `src/plat/stm32f4/main.c`, `ce_ts.c` | `can_rx.cpp`, `tunerstudio.cpp`, `stm32_common.cpp` |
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
   3 s of running. Any other reset (power, pin) clears them.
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

Seed/key protection and memory upload are off, as in rusEFI's build. No STM32F7 bootloader yet (the
f7 platform branch is not in this tree); the core code is the same, `ce_blt_cfg.unit` selects the
flash programming unit (32 bytes for H7).

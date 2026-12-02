# cefi

Engine-control firmware for the [miata-ecus](https://github.com/v3ai/miata-ecus) boards
(STM32F405VG; STM32F407VG up to rev 0.11), written as a small replacement for rusEFI.

**Building it needs a POSIX shell and `arm-none-eabi-gcc`. Nothing else.** There is no
make, no Java, no Python, no RTOS, no vendor HAL, no submodules and no code generator
apart from one ~100-line C program that writes the TunerStudio `.ini`. The engine logic
follows the [Universal C](https://github.com/v3ai/universal-c) rules (copied into
[docs/UNIVERSAL_C.md](docs/UNIVERSAL_C.md)).

> **Status: not yet run on an engine.** Everything below the "Verified" heading was
> tested in simulation (host and an emulated Cortex-M4). Nothing has run on a real
> board or car. Read [Before it goes in a car](#before-it-goes-in-a-car) first.

## Building

```sh
./build.sh            # firmware: build/fw/cefi.bin and cefi.hex (flash at 0x08000000)
./build.sh test       # engine tests on the host (needs a host cc)
./build.sh strict     # the tests under gcc and clang at -std=c89 c99 c11 c17 c2x
./build.sh armtest    # the same tests on an emulated Cortex-M4 (needs qemu-system-arm)
./build.sh ini        # regenerate ini/cefi.ini (needs a host cc)
./build.sh all        # test, strict, fw and armtest
```

`build.sh` finds `arm-none-eabi-gcc` on `PATH`, or in `~/.local/opt/arm-gnu-toolchain-*/bin`
(for example the Arm GNU Toolchain tarball, unpacked with no installer). Set `CROSS=` to a
prefix to override it. It was tested with Arm GNU Toolchain 14.2.Rel1, the same version
rusEFI's CI pins. Only the `fw` target needs the cross compiler. The other targets need a
host C compiler. The generated `ini/cefi.ini` is committed, so a host compiler is optional.

## Flashing

This is the same as rusEFI on this board ([miata-ecus BUILD.md §5](https://github.com/v3ai/miata-ecus/blob/main/BUILD.md)):
put the board in ST's DFU mode, then run

```sh
dfu-util -a 0 -s 0x08000000:leave -D build/fw/cefi.bin
```

STM32CubeProgrammer also works. The firmware occupies flash sectors 0–10. The tune is kept
in sector 11 (0x080E0000), which a `dfu-util` flash of `cefi.bin` does not erase. Flashing
is not part of the build. Any tool that writes a `.bin` to 0x08000000 will do.

## Tuning

Open `ini/cefi.ini` in TunerStudio as a new project and connect over USB. cefi appears as a
USB serial port. It speaks the same framed protocol rusEFI uses (msEnvelope_1.0: length,
payload, CRC32).

- Edits apply live, but only once the whole tune passes its checks. A half-typed bin
  axis never reaches the engine; the "TUNE BAD" indicator shows while one is pending.
- **Burn** writes flash. It is refused (busy) while the engine turns, because a sector
  erase stalls the CPU for 1–2 s.

## What it does

| | |
|---|---|
| Triggers | Miata NA CAS (1990–97, 4 SGT + 2 SGC windows) and NB (1999–2005, 4-tooth crank + 3-tooth cam). Wasted spark / batch fuel after 360° sync, coil-on-plug / sequential after 720° sync. |
| Fuel | Speed density: VE(rpm, MAP) 16×16, lambda target 8×8, IAT and displacement, injector flow and dead time vs. battery, warm-up, cranking pulse vs. coolant, TPS-rate acceleration enrichment. |
| Spark | Advance(rpm, MAP) 16×16, dwell vs. battery with a max-dwell cut-off, fixed cranking advance. |
| Protection | Rev limiter with hysteresis (fuel cut), stall detection (all outputs off within 500 ms), coolant-sensor failure treated as warm with the fan on, MAP-sensor failure flagged on the check-engine lamp (no fallback load yet), watchdog, every output forced low on any fault. |
| Outputs | Fuel pump (prime, then while turning), fan (coolant thermostat, or on if the sensor fails), main relay (optional, 2003–05), check-engine lamp, LEDs. |
| Not done (rusEFI has these) | Idle air control, closed-loop lambda, the on-board wideband (CAN / its UART), knock, VVT control, boost, CAN, SD logging, Lua, launch control, flex fuel, A/C. The pins are defined in `board.h` and held low. |

## Layout

```
src/core/          the engine, in Universal C (C89, no UB, integers only, no hardware)
  ce_math          fixed-point helpers, interpolation, CRC32
  ce_cfg           the tune page: one X-macro list -> struct, LE codec, field table
  ce_trig          NA / NB trigger decoders
  ce_sched         sorted output-event queue
  ce_engine        sensors, fuel and spark, per-tooth scheduling, output channels
  ce_ts            TunerStudio protocol
src/plat/stm32f4/  the board (C99, platform-specific per UNIVERSAL_C.md §11)
  stm32f4.h        the registers used, from RM0090; no vendor headers
  board.h          miata-ecus pin map
  hw.c             clocks, safe outputs, TIM2 timer, EXTI trigger inputs, ADC+DMA, IWDG, tune flash
  usb.c            USB CDC-ACM (polled)
  main.c           start-up, 1 kHz loop, tuner link
src/plat/qemu/     start-up for running the tests on an emulated Cortex-M4
tests/             unit tests and an engine simulator
tools/mkini.c      writes ini/cefi.ini from tools/cefi.ini.in and the tune layout
```

All times are 32-bit microseconds and all angles are centidegrees from cylinder 1
compression TDC; there is no floating point anywhere. The trigger and output-timer
interrupts share one priority, so the event queue needs no locks. The 1 kHz loop
computes the next targets and swaps them in with interrupts masked.

## Verified

- 141 host tests pass. They cover the math, the tune layout (every field in bounds,
  aligned and non-overlapping, with a round trip through the codec), the fuel equation
  against a hand calculation, and the protocol (split frames, CRC errors, range errors,
  two commands in one chunk, timeouts). The engine simulator runs NA and NB patterns
  through cranking, 1000↔6000 rpm ramps, a noise glitch and resync, the rev limiter, a
  stall, COP/sequential at 6000–7000 rpm, and NB cam phases of +25° and −30°. It checks
  every spark angle (±0.15°), dwell (±3 µs), pulse width (±1 µs) and injector-end angle.
- The tests compile with zero warnings under gcc and clang at C89, C99, C11, C17 and
  C2x with `-Wall -Wextra -pedantic-errors -Werror -Wconversion -Wsign-conversion` and
  friends. They pass under ASan and UBSan.
- The tests produce bit-identical results (the same digest) on x86-64 and on a
  Cortex-M4 under QEMU.
- The firmware image boots on QEMU's STM32F405 machine (`netduinoplus2`) and runs its
  1 kHz loop. It loads the factory tune, enables the drivers after the delay and ends
  the pump prime. It also takes the "no crystal" path, which QEMU forces, and leaves USB
  off as intended. The interrupt vectors were checked in the ELF.

## Before it goes in a car

None of this is verified, and some of it cannot be checked without hardware:

1. **USB enumeration and the flash writer** have never run on real silicon. QEMU has no
   STM32 USB or flash-controller model.
2. **ADC scaling**: compare the TunerStudio gauges for MAP, coolant, IAT, TPS and
   battery with a meter.
3. **Trigger and timing.** Use a stimulator or the real distributor/CAS on the bench,
   with the coils and injectors disconnected, and confirm 360° then 720° sync. The **NA
   trigger offset** and **NB cam sync angle** defaults are calculated, not measured.
   Before driving, idle the car, point a timing light at the crank pulley, and adjust
   `trigger_offset` until the light agrees with the Advance gauge.
4. **Injector data** (flow, dead time), the **VE table**, and the **dwell** for your
   coils. The factory tune is a generic starting point for a 1.6 NA, not a calibration.
   Set `displacement_cc` for a 1.8.
5. Watch the outputs with a scope or LEDs before connecting coils. A coil held on
   overheats; the max-dwell cut-off and stall timeout exist to prevent that, but they
   have only been tested in simulation.

## Fact-check of the earlier answer

You pasted an earlier assistant's answer about what rusEFI needs to build. Each claim was
checked against the rusEFI, ChibiOS and universal-c repositories:

| Claim | Verdict |
|---|---|
| "I couldn't find v3ai/universal-c" | **Wrong.** It exists. It is a coding standard (one Markdown file with `port.h` and `p_util.c` given inline), not a library or a toolchain. |
| rusEFI needs `arm-none-eabi-gcc` | **True, but incomplete.** The firmware is C++ (g++, libstdc++, and magic_enum, which needs C++17), not just C. CI pins Arm GNU Toolchain 14.2.Rel1. |
| It needs `make` | **True**: GNU make, driving ChibiOS's `rules.mk`. |
| ChibiOS is the main dependency, as a submodule | **True but incomplete.** Other submodules include Lua 5.4, luaaa, OpenBLT, hex2dfu, libfirmware, uzlib, magic_enum, the wideband firmware, ChibiOS-Contrib and googletest. |
| A Java step generates config code | **True.** `firmware/gen_config.sh` runs Gradle (`./gradlew :config_definition:shadowJar …`) to build the tool that turns `rusefi_config.txt` into C headers and the `.ini`. The answer missed that some boards' generated files are committed, so not every build runs it. |
| The build scripts are shell | **True, but they are bash** and use bashisms, so they are not POSIX `sh`. |
| Python is needed | **Not checked.** Some helper scripts use it; whether a plain firmware build needs it was not confirmed. |
| MSYS on Windows | **Not checked** (Windows only). |
| ChibiOS = RT kernel + HAL + board files + FatFs + NIL, built with plain make | **True.** |
| "ChibiOS is GPL with commercial licensing" | **Oversimplified.** RT and NIL are GPLv3 or commercial. The HAL is Apache-2.0. |
| Minimum would be the compiler plus a shell | **Achievable, as shown here**, but only by not using rusEFI's code: rusEFI's C++, generator and RTOS cannot be built that way. cefi is a new, much smaller implementation, not a port. |

## Licence

MIT; see [LICENSE](LICENSE). No rusEFI (GPL) code or tables were copied. Pin
assignments and board facts come from miata-ecus (MIT).
`docs/UNIVERSAL_C.md`, `src/core/port.h` and `src/core/p_util.*` come from
v3ai/universal-c, **which has no licence file**. Add one there, or confirm those files
may be distributed under MIT.

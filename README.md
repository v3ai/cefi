<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/logo-white.svg">
    <img src="docs/logo-black.svg" alt="cefi" width="420">
  </picture>
</p>

# cefi

Engine-control firmware written as a small replacement for rusEFI, and being extended into a
full one by translating rusEFI's code into Universal C ([docs/PORTING.md](docs/PORTING.md),
[docs/PARITY.md](docs/PARITY.md)). Boards so far: the
[miata-ecus](https://github.com/v3ai/miata-ecus) boards (STM32F405VG; STM32F407VG up to
rev 0.11) and rusEFI's Proteus (F4). Adding an STM32F4 board means writing one header;
see [docs/BOARDS.md](docs/BOARDS.md). Engines with 1–12 cylinders, any firing order, on
the Miata triggers, any missing-tooth wheel, Toyota 36-2, Subaru 36-2-2-2, Subaru 6/7 or
most of rusEFI's trigger types through its own shapes and decoder.

**Building it needs a POSIX shell and `arm-none-eabi-gcc`. Nothing else.** There is no
make, no Java, no Python, no RTOS, no vendor HAL, no submodules and no code generator
apart from one ~250-line C program that writes the TunerStudio `.ini`. The engine logic
follows the [Universal C](https://github.com/v3ai/universal-c) rules (copied into
[docs/UNIVERSAL_C.md](docs/UNIVERSAL_C.md)).

> **Status: not yet run on an engine.** Everything below the "Verified" heading was
> tested in simulation (host and an emulated Cortex-M4). Nothing has run on a real
> board or car. Read [Before it goes in a car](#before-it-goes-in-a-car) first.

## Building

```sh
./build.sh            # firmware for miata-ecus: build/fw/miata-ecus/cefi.bin and .hex
BOARD=proteus-f4 ./build.sh fw   # firmware for another board (src/boards/<name>)
./build.sh boards     # firmware for every board
./build.sh test       # engine tests on the host (needs a host cc)
./build.sh strict     # the tests under gcc and clang at -std=c89 c99 c11 c17 c2x
./build.sh armtest    # the same tests on an emulated Cortex-M4 (needs qemu-system-arm)
./build.sh bench      # instructions per trigger tooth on the emulated Cortex-M4 (tools/bench.c)
./build.sh ini        # regenerate ini/cefi.ini (needs a host cc)
./build.sh stim       # the trigger stimulator firmware for a bench, see docs/BENCH.md
./build.sh all        # test, strict, every board's fw, the stim fw and armtest
```

`build.sh` finds `arm-none-eabi-gcc` on `PATH`, or in `~/.local/opt/arm-gnu-toolchain-*/bin`
(for example the Arm GNU Toolchain tarball, unpacked with no installer). Set `CROSS=` to a
prefix to override it. It was tested with Arm GNU Toolchain 14.2.Rel1, the same version
rusEFI's CI pins. Only the `fw` target needs the cross compiler. The other targets need a
host C compiler. The generated `ini/cefi.ini` is committed, so a host compiler is optional.

The miata-ecus firmware builds in the on-board wideband controller's firmware, so the
"Flash the wideband controller" button in TunerStudio works:
`src/boards/miata-ecus/wbo_f103.bin`, a copy of miata-ecus's own build of rusEFI's wideband
project (MIT), with its provenance and sha256 in `wbo_f103.txt`. To build in another image,
or none:

```sh
WBO_IMAGE=path/to/wideband.bin ./build.sh fw
WBO_IMAGE=none ./build.sh fw
```

The image is turned into a C array with `od`.

## Flashing

This is the same as rusEFI on these boards ([miata-ecus BUILD.md §5](https://github.com/v3ai/miata-ecus/blob/main/BUILD.md)):
put the board in ST's DFU mode, then run

```sh
dfu-util -a 0 -s 0x08000000:leave -D build/fw/miata-ecus/cefi.bin
```

(or `build/fw/<board>/cefi.bin` for another board). On a Proteus this replaces rusEFI's
OpenBLT bootloader as well, so going back to rusEFI means flashing its full image (with
the bootloader) the same way.

STM32CubeProgrammer also works. The firmware occupies flash sectors 0–9 (768 KB). The tune is kept
in sectors 10 and 11 (0x080C0000 and 0x080E0000, two copies), which a `dfu-util` flash of `cefi.bin` does not erase. Flashing
is not part of the build. Any tool that writes a `.bin` to 0x08000000 will do.

Optionally cefi can sit behind an OpenBLT-compatible bootloader (USB and CAN, rusEFI's ids),
so later updates need no DFU mode: `./build.sh blt` builds it with the application behind it,
see [docs/BOOTLOADER.md](docs/BOOTLOADER.md). The plain build above is unchanged.

## Tuning

Open `ini/cefi.ini` in TunerStudio as a new project and connect over USB. cefi appears as a
USB serial port. It speaks the same framed protocol rusEFI uses (msEnvelope_1.0: length,
payload, CRC32).

- Edits apply live, but only once the whole tune passes its checks. A half-typed bin
  axis never reaches the engine; the "TUNE BAD" indicator shows while one is pending.
  Every number must also be within the limits TunerStudio shows for it, so a damaged or
  hand-edited tune is refused rather than run.
- Trigger, cylinder-count and output-assignment changes restart the engine core, so
  with the engine running they wait until it stops. The rest of the same edit applies
  at once.
- **Burn** writes flash. It is refused (busy) while the engine turns or an output pulse
  (a bench test, the priming squirt) is still running, because a sector erase stalls the
  CPU for 1–2 s.

### Importing a rusEFI tune

`tools/msq2cefi.c` converts a TunerStudio `.msq` saved from rusEFI into a cefi `.msq`:

```
./build.sh tools
build/msq2cefi my-rusefi-tune.msq my-cefi-tune.msq      # --pullup 3.3 for a 3.3 V divider
```

In TunerStudio, open a project made with `ini/cefi.ini`, use File → Load tune (.msq), pick
the result, check it, then Burn. The tool starts from cefi's factory tune and carries over
what has a cefi counterpart: VE, ignition and lambda/AFR target tables with their axes
(resampled by interpolation to cefi's 16×16 and 8×8, AFR divided by the stoichiometric
ratio), injector flow and dead time, displacement, cylinder count, firing order, ignition
and injection mode, load mode, the trigger (Miata NA and NB, 60-2, 36-1, 36-2, 32-2 and
custom toothed wheels on cefi's own decoders; any other rusEFI trigger type cefi can run
on rusEFI's shape and decoder, `trig_rusefi`), CLT and IAT thermistors (Steinhart-Hart through rusEFI's three
points, voltages for a 5 V pull-up), MAP and TPS calibration, cranking fuel and dwell,
warm-up, coolant timing and rev-limit curves, idle targets and PID, fans and rev limit.

It prints a report: every constant mapped (rusEFI name to cefi name), every value clamped to
cefi's limits, what could not be carried over, and what is missing from the file. The exit
status is 0, or 2 if the result is written but cefi's tune check would refuse it or a
setting such as the firing order had to be guessed (the report says which). The tool
refuses to write over its input. Treat the result as a starting point: check timing with a light
(`trigger_offset`, edge polarity), the sensor curves against a meter, and everything the
report lists as not carried over (acceleration enrichment, after-start enrichment, boost,
VVT, launch, pin assignments). rusEFI's names and units are taken from its public
`rusefi_config.txt` and `tunerstudio.template.ini`.

`./build.sh test` builds the tool and runs `tests/msq2cefi_test.sh` (a rusEFI-style
fixture in `tests/fixtures/`, axis rescaling, clamping, and damaged input under the address
and undefined-behaviour sanitizers).

## What it does

Every rusEFI feature this board has hardware for, except a few tools. The full
list, with what is missing and why, is in [docs/FEATURES.md](docs/FEATURES.md).

| | |
|---|---|
| Engines | 1–12 cylinders, any even-fire firing order. Ignition: coil on plug, wasted spark (even counts) or one coil through a distributor. Injection: sequential, batch or simultaneous. Each cylinder's injector and coil can go to any engine output (tune: `inj_pin`, `ign_pin`). Coil on plug and sequential need 720° sync; until then cefi runs wasted spark and batch fuel. |
| Triggers | Miata NA CAS (1990–97, 4 SGT + 2 SGC windows) and NB (1999–2005, 4-tooth crank + 3-tooth cam, cam phase measured for VVT). Missing-tooth wheels with 3–120 tooth positions and 1–3 missing (36-1, 60-2, 24-1, 12-1, ...), on the crank or the cam. A crank wheel gives 360° sync; add a one-tooth cam for 720° sync and VVT phase. `trigger_offset` is the angle of the first tooth after the gap, from TDC 1. Table-driven shapes (`trigger_type` = table shape, `trig_shape`): Toyota 36-2, Subaru 36-2-2-2 (EJ crank) and Subaru 6/7 (crank + 7-tooth cam); `trigger_offset` is then the angle of the shape's tooth 0. rusEFI's trigger types (`trigger_type` = rusEFI trigger, `trig_rusefi`, with `trig_rf_cam` and the tooth counts for its custom wheel): rusEFI's shapes and decoder; `trigger_offset` is minus rusEFI's `globalTriggerAngleOffset`. Shapes that turn once per cycle give 720° sync; crank shapes give 360° sync until rusEFI's cam decoding (`vvt_cam_*`: cam input 1 on the cam channel, any rusEFI VVT mode) names the turn, then 720° sync and the cam's VVT position. Shapes that repeat within a turn (NB2, Nissan, ...) fire only once the cam has named it, and need the cam input; two-stroke shapes and those without a single sync tooth are refused. For the Miata NB, cefi's own NB decoder stays the default. |
| Fuel | Speed density, alpha-N or MAF. VE 16×16, lambda target 8×8, injection-phase table, warm-up, after-start, cranking (with flood clear), priming pulse, TPS-rate acceleration enrichment, per-cylinder trim, closed-loop short-term trim (idle/cruise/power), overrun cut, flex fuel, returnless-rail compensation. |
| Spark | Advance 16×16 with IAT, coolant, flex and idle corrections, per-cylinder trim, per-cylinder knock retard, soft rev-limit retard, fixed timing for a timing light, dwell vs. battery with a max-dwell cut-off. |
| Air and actuators | Idle valve (open or closed loop, A/C and fan bumps, cranking taper, coasting minimum), NB2 VVT (PID on cam phase), boost (open or closed loop), NB alternator (PID), fans 1 and 2, A/C, fuel pump, main relay with key sense, O2 heater, nitrous, tach, two generic PWM tables (VICS, purge…). Each auxiliary pin takes any function. |
| Protection | Rev limit (fuel, spark or both) with a coolant curve, overboost cut, lean cut, launch control and no-lift shift, MAP fallback from TPS and rpm, sensor-failure flags on the check-engine lamp, stall detection, watchdog, every output low on any fault. |
| Communication | TunerStudio over USB with presets for every NA/NB, a bench test and reboot/DFU buttons. CAN: the on-board wideband (lambda in, heater control out), rusEFI-compatible broadcast, OBD-II mode 01. SD-card logs in MLG format. Wideband firmware update over its UART. |
| Not done | tooth logger, long-term trim, multispark, USB access to the SD card. See [docs/FEATURES.md](docs/FEATURES.md). |

## Layout

```
src/core/          the engine, in Universal C (C89, no UB, no hardware)
  ce_math          fixed-point helpers, interpolation, CRC32
  ce_cfg           the tune page 1: one X-macro list -> struct, LE codec, field table
  ce_cfg2, ce_p2_* the second tune page (20 KB) in per-area files; page 3 is the Lua script text, see docs/TUNE_LAYOUT.md
  ce_store         the tune in flash: CRC-checked records for both pages
  ce_presets       starting tunes for each NA / NB
  ce_trig          NA / NB and missing-tooth trigger decoders, NB cam phase
  ce_trigtab       table-driven trigger shapes (Toyota 36-2, Subaru 36-2-2-2, 6/7)
  ce_trigrf        rusEFI's trigger shapes, decoder and cam side (ce_tw, ce_tdec, ce_tcam) on the engine
  ce_sched         sorted output-event queue
  ce_engine        sensors, fuel and spark, cuts, per-tooth scheduling, output channels
  ce_aux           idle, VVT, boost, alternator, fans, A/C, relays, GPPWM, nitrous, bench test
  ce_ctl           PID, software PWM, frequency inputs
  ce_knock         Goertzel filter, dB, per-cylinder retard
  ce_can           wideband, rusEFI broadcast, OBD-II
  ce_fat, ce_mlg   FAT32 appender, MLG log writer, the SD logger
  ce_wbf           STM32 ROM-bootloader client (wideband firmware update)
  ce_ts            TunerStudio protocol
src/boards/<name>/board.h   one board: pins, peripherals, factory-tune changes
src/plat/stm32common/  main.c: start-up, 1 kHz loop, tuner link, CAN, SD log, commands, for every platform
src/plat/stm32f4/  STM32F405/407/427/429 (C99, platform-specific per UNIVERSAL_C.md §11)
  stm32f4.h        the registers used, from RM0090; no vendor headers
  board_cfg.h      what a board header provides, and the defaults
  hw.c             clocks (crystal measured), outputs, TIM2 timer, EXTI inputs, ADC+DMA,
                   IWDG, tune flash
  periph.c         aux PWM, switches, knock ADC3, CAN1/2, SD on SPI1/2/3, wideband UART, DFU
  usb.c            USB CDC-ACM (polled)
src/plat/stm32f7/  STM32F74x/75x/76x/77x (Cortex-M7, 216 MHz): the F4 platform with the F7 clock tree, flash
                   sectors (flash_geom.h), SPI, USART and USB core settings; a board selects it with a
                   `plat` file (src/boards/proteus-f7); registers from RM0385/RM0410; the bootloader is
                   src/plat/blt/f7 (./build.sh blt with an F7 board); no TunerStudio UART (rusEFI's F7
                   builds have none)
src/plat/stm32h7/  STM32H743 and H723 (Cortex-M7, 400 MHz), the F4 platform's files plus clock.c, adc.c and
                   flash.c (the tune store in 256-bit flash words); see docs/STM32H7.md
src/plat/qemu/     start-up for running the tests on an emulated Cortex-M4 (and M7)
tests/             unit tests and an engine simulator
tools/mkini.c      writes ini/cefi.ini from tools/cefi.ini.in and the tune layout
tools/msq2cefi.c   host tool: rusEFI .msq -> cefi .msq (see Tuning)
```

All times are 32-bit microseconds and all angles are centidegrees from cylinder 1
compression TDC. Floating point is allowed only under the rules in docs/PORTING.md, which
keep the host and Cortex-M4 builds bit-identical. The trigger and output-timer
interrupts share one priority, so the event queue needs no locks. The 1 kHz loop
computes the next targets and swaps them in with interrupts masked.

## Verified

- 1016 host tests pass, and a stress test is recorded in
  [docs/STRESS.md](docs/STRESS.md).
- The host tests cover the math, the tune layout (every field in bounds,
  aligned and non-overlapping, with a round trip through the codec), the fuel equation
  against a hand calculation, and the protocol (split frames, CRC errors, range errors,
  two commands in one chunk, timeouts). The engine simulator runs NA and NB patterns
  through cranking, 1000↔6000 rpm ramps, a noise glitch and resync, the rev limiter, a
  stall, COP/sequential at 6000–7000 rpm, NB cam phases of +25° and −30°, and 1, 2, 3,
  5, 6, 8 and 12-cylinder layouts in every ignition and injection mode. It checks
  every spark angle (±0.15°), dwell (±3 µs), pulse width (±1 µs) and injector-end angle.
- The rest is tested in pieces:
  - PID limits; PWM edges and mid-period duty changes; frequency inputs across the clock
    wrap; the cosine, dB and Goertzel maths.
  - Every preset passes the tune check.
  - Engine features:
    - overrun cut and its resume;
    - closed-loop trim walking to ±10 % and the fuel following;
    - a knock tone retarding one cylinder, its limit and recovery;
    - A/C delay, fan and idle bump;
    - bench pulses and the key-on prime;
    - the output-channel table.
  - CAN: wideband frames in (and going stale), OBD-II answers and support bitmaps, broadcast
    timing.
  - FAT32 on a RAM disk, with and without an MBR, multi-cluster files, a root directory
    that grows, remount, write errors.
  - MLG: header, field descriptors and exact float encodings; the logger end to end.
  - The wideband flasher against a simulated F103 bootloader: retries, extended erase,
    corrupted flash caught by read-back, a dead bootloader.
- The tests compile with zero warnings under gcc and clang at C89, C99, C11, C17 and
  C2x with `-Wall -Wextra -pedantic-errors -Werror -Wconversion -Wsign-conversion` and
  friends. They pass under ASan and UBSan.
- The tests produce bit-identical results (the same digest) on x86-64 and on a
  Cortex-M4 under QEMU.
- The firmware image boots on QEMU's STM32F405 machine (`netduinoplus2`) and runs its
  1 kHz loop. It loads the factory tune, enables the drivers after the delay and ends
  the pump prime. It also takes the "no crystal" path, which QEMU forces, and leaves USB
  off as intended. The interrupt vectors were checked in the ELF.
  - Read from QEMU's monitor with no sensors connected, the engine state was as
    expected: failed-sensor flags, the 80 °C coolant fallback, fan and check-engine lamp
    on, idle valve at its cranking position, drivers enabled, the prime pulse fired, and
    the SD log reporting "no card".
  - CAN stays off when the controller does not start (QEMU has no CAN model).
- `./build.sh ini` output was cross-checked by script: every table, curve, gauge,
  indicator, menu and button refers to something defined, and no name is both a constant
  and a channel. It has not been opened in TunerStudio yet.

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
   For other cars, load a preset (Settings → Start from a car), then Burn.
5. Watch the outputs with a scope or LEDs before connecting coils. A coil held on
   overheats; the max-dwell cut-off and stall timeout exist to prevent that, but they
   have only been tested in simulation.
6. **The peripherals added in 0.2 have only been compile-checked and booted in QEMU**,
   which models none of them: CAN2, the SD card on SPI2, knock sampling on ADC3, the
   auxiliary-pin PWM, the VSS/flex inputs, the wideband UART and its BOOT0/NRST, and
   reboot to DFU. Check each on the bench. For CAN, see wideband frames arrive and the
   lambda gauge move. Format a card FAT32, log, and open the MLG file in MegaLogViewer.
   Read the PWM frequencies on a scope. Spin the speedometer cable.
7. **Gains and thresholds are starting guesses.** Set the knock threshold curve from logs
   of a healthy engine (`knockLevel`) before trusting knock retard. Tune the idle, VVT
   and alternator PID gains on the car. Measure the VVT cam offset (`vvt_offset`) with
   the valve off. The boost and nitrous controls have no safe default for your hardware.
8. **The wideband flasher** writes whatever image `WBO_IMAGE` points at to the F103.
   Build that image for this board (rusEFI's wideband project) and keep the board's SWD
   header reachable in case a flash goes wrong.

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

GPL v3 or later, with rusEFI's three additional terms (off-road use, not emissions
compliant, not for manned aircraft); see [LICENSE](LICENSE). cefi is being extended
into a full rusEFI replacement by translating rusEFI's code into Universal C, so it
carries rusEFI's licence. Each translated file names its rusEFI source file and commit
([docs/PORTING.md](docs/PORTING.md)). Up to version 0.3 cefi was MIT and contained no
rusEFI code; that history stays available under MIT.

Pin assignments and board facts come from miata-ecus (MIT). `docs/UNIVERSAL_C.md`,
`src/core/port.h` and `src/core/p_util.*` come from v3ai/universal-c, **which has no
licence file**. Add one there, or confirm those files may be distributed under the GPL.

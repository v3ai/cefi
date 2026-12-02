# Roadmap: cefi as a general rusEFI replacement

Goal: any board rusEFI runs on can run cefi, built from a POSIX shell and a cross compiler
only, with the engine logic in Universal C. 0.2 covered the miata-ecus board. What follows
removes the Miata assumptions, then widens hardware support, then fills the remaining
features.

## Milestone 0: the bench

1. **Done: trigger stimulator.** `./build.sh stim` builds a second firmware that plays
   Miata NA, NB and N-M wheel patterns (optional cam tooth, cam phase, rpm ramps) out of
   two pins of an STM32F407 Discovery, driven over USB serial. The pattern geometry is
   shared with the tests' simulator (`src/core/ce_stim.c`). See [BENCH.md](BENCH.md).
   Not done: a UART command path (Nucleo boards), VR-level output, patterns beyond the
   three above, and a run on real hardware and an ECU.

## Phase 1: the engine, not the Miata (core, testable on the host)

1. **Done (0.3):** **Any cylinder count (1–12) and firing order.** Even-fire spacing from the cylinder
   count. Each cylinder gets its own logical injector and coil channel. Ignition modes:
   individual coils, wasted spark and one coil (distributor). Injection modes:
   sequential, batch and simultaneous. Per-cylinder trims and knock for all 12.
2. **Generic trigger wheels.** Done (0.3): missing-tooth wheels (36-1, 60-2, 24-1, 12-1,
   any N-M) on the crank or the cam, with optional one-tooth cam sync. Later:
   36-2-2-2, GM 24x/7x, Honda, Nissan, Mitsubishi, Ford EDIS and the rest of rusEFI's
   list. Each comes with a simulator pattern in the tests.
3. **Odd-fire and V engines** (per-cylinder TDC table).

## Phase 2: boards

4. **Done (0.3): board definitions as data:** one header per board
   (`src/boards/<name>/board.h`), chosen with `BOARD=name ./build.sh fw`. The header gives
   the outputs, inputs, ADC channels, and the CAN, SD, knock and wideband peripherals.
   The platform code is shared per MCU family. The crystal is measured at start-up.
   Injector, coil, auxiliary and tach outputs are chosen in the tune, as in rusEFI.
   Boards: miata-ecus, and Proteus F4 (from rusEFI's pin files; not yet run on one).
5. **More STM32F4 boards** (Hellen family, uaEFI, Frankenso, ...), then **STM32F7 and
   STM32H7** (rusEFI's other families): clocks, flash layout and peripheral differences.
   Also on the list: choosing trigger inputs (VR or Hall) in the tune.
6. **Per-board .ini**: pin-name lists in the generated `.ini`.

## Phase 3: the rest of rusEFI

7. **Electronic throttle:** pedal, two TPS sensors with plausibility checks, a DC motor
   on an H-bridge, PID with feed-forward, idle through the throttle, and the safety
   cut-offs.
8. **Stepper idle valves**, multispark, dwell vs. rpm, long-term fuel trim, narrowband
   closed loop, oil/fuel pressure protection, 4 GPPWM channels, MAP-based acceleration
   enrichment and wall wetting.
9. **Tooth and composite loggers**, and the TunerStudio trigger scope.
10. **GDI and the high-pressure pump**, for the boards that drive them.
11. **SD over USB (mass storage)**, a USB bootloader, and CAN-bus extras (DBC export,
    CAN sensors and outputs).
12. **Lua**: still out. It needs a full interpreter and allocator, against the "minimum
    external software" rule. If it is wanted, the plan is a small, separately built
    module that boards can leave out.

Each step lands with tests: the host suite, the strict compiler matrix, the same digest
on an emulated Cortex-M4, and a QEMU boot of every board that has a QEMU machine.

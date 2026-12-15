# Roadmap: serving most rusEFI users

Goal: most people who run rusEFI today could switch to cefi without new hardware, and
without re-tuning from nothing. cefi is still built from a POSIX shell and a cross
compiler, with the engine logic in Universal C.

## Where things stand (2026-12, after the rusEFI port was integrated)

Since 2026-12-08 rusEFI's code is translated into cefi area by area (docs/PORTING.md); the
ported areas were merged on one branch and checked together on 2026-12-15. Counted in
[PARITY.md](PARITY.md) ("1. Totals per area"): of 588 rusEFI features, 259 are done and
run by the engine, 134 partial, 109 ported as libraries (tested against rusEFI's numbers,
on the tune, but not yet run by a platform), 8 missing and 78 not applicable.

Run by the engine:
- 1-12 cylinders with any firing order; coil-on-plug, wasted spark and single-coil
  ignition; sequential, batch and simultaneous injection;
- 100 of rusEFI's 104 trigger types, byte for byte against rusEFI's trigger export and
  replayed from 53 real-engine captures, with rusEFI's cam decoders;
- the Miata-relevant rusEFI feature set (docs/FEATURES.md), rusEFI's fans, OBD-II, CAN
  dashes, TunerStudio over CAN, the tooth and composite logger, Lua 5.4 with rusEFI's
  bindings (several setters stored only);
- 49 boards on STM32F4, STM32F7, STM32H7 and AT32F435, each with rusEFI's pin-out.

Ported as libraries, not yet run (each needs the platform hooks and a hardware check):
the electronic throttle, GDI, the idle controller and stepper, VVT, boost, the
transmission controller, long-term fuel trim, the second tables and blends, launch,
traction and the limp manager, multispark and the rest of rusEFI's ignition corrections.

It has been stress-tested in simulation (docs/STRESS.md), but **never run on hardware**:
not the engine control, not the stored tune's upgrade path, not any board.

## Who the users are

rusEFI publishes no user counts, so the shares below are estimates; treat them as
guesses. rusEFI's tree (checked 2026-12) has:
- 26 board folders, plus 31 boards in the Hellen family: Hellen, uaEFI and AlphaX;
- 104 trigger types (rusEFI 4185dc5: `trigger_type_e` 0..104, the last a placeholder).

Most current boards build for STM32F4 or STM32F7, and Proteus also for H7.

| Group | Rough share | What they need from cefi |
|---|---|---|
| Hellen-family plug-and-play boards (VAG, Nissan, BMW, Hyundai, Honda, GM, Miata, ...) | 25–30 % | The Hellen MCU modules on F4 and F7, carmaker triggers, often an electronic throttle, CAN integration with the car |
| uaEFI family | 15–20 % | F4/F7, dual electronic throttle, missing-tooth or carmaker triggers |
| Proteus | 15–20 % | F4, F7 or H7, up to 12 cylinders, often an electronic throttle |
| microRusEFI, Frankenso, older F4 boards | 10–15 % | F4, one electronic throttle on microRusEFI |
| AlphaX and others | 5–10 % | Like Hellen; the 4K-GDI board needs GDI |
| Across all groups | — | Their existing tune, and a tooth logger to diagnose sync |

"Most users" therefore means: STM32F4 **and** F7, the Hellen module, the common
carmaker triggers, an electronic throttle, a rusEFI tune import, and CAN integration
with the car. It also needs proof on hardware first.

## Milestones

Ordered by how many users each unblocks and by what depends on what. Sizes are rough,
in person-months of focused work. Each milestone ends with a test you can run.

### M0. Proof on hardware (everyone; 1–2 months plus parts)

Nothing else counts until a car runs on cefi.

1. **Stimulator build.** Done in software: `./build.sh stim` builds firmware for an
   STM32F407 Discovery that plays the Miata NA, NB and N-M wheel patterns (optional cam
   tooth, cam phase, rpm ramps) out of two pins, driven over USB serial. The pattern
   geometry is shared with the tests' simulator (`src/core/ce_stim.c`); see
   [BENCH.md](BENCH.md). Still to do: run it on a Discovery against an ECU, the script
   that compares a logic-analyzer capture with the simulator, a UART command path for
   Nucleo boards, VR-level output, and the table-driven shapes from M2.
2. **Robustness items from the stress test:**
   - timestamp trigger edges with timer input capture;
   - ~~precompute the angle-to-time conversions once per tooth~~ done: about 5,400 → 1,940
     instructions per tooth (12 cylinders, 60-2, 8000 rpm; `./build.sh bench`). Under 1,000
     needs the cylinder loops to skip cylinders that cannot fire in this tooth and a
     cheaper wheel decoder (about 600 of the 1,940 are the decoder);
   - ~~make SD logging non-blocking~~ done: a per-tick SPI budget and resumable FAT and
     logger code (see docs/STRESS.md); still to do on hardware: run it with real cards.
3. **miata-ecus bench → car.** Confirm USB, tune flash, the ADC readings and both trigger
   types against the stimulator, then use a timing light and drive. Log 100 km.
4. **Proteus F4 bench**, with the same stimulator run.

*Exit:* a Miata driven on cefi. The hardware-in-the-loop run matches the host digest for
NA, NB, 36-1 and 60-2. Coverage: about 5 % of users, plus anyone happy to bench-test.

### M1. Make switching cheap (everyone; about 1 month)

1. **Done: import a rusEFI tune** (`tools/msq2cefi.c`, see README, Tuning). Carried
   over: VE, ignition and lambda tables with axes (resampled), injector flow and dead
   time, engine basics, trigger, CLT/IAT/MAP/TPS calibration, cranking, warm-up, dwell,
   idle, rev limits, fans. It lists every setting it could not carry over. Not yet:
   after-start and acceleration enrichment, 2-D timing corrections, the injection phase
   table, boost/VVT/launch settings, output assignments, rusEFI MAP sensor types other
   than MPX4250/MPX4100, and trigger edge polarity. `trigger_offset` is carried over for
   wheels with the sign reversed, which must be confirmed with a timing light; the cefi
   `.msq` has not yet been opened in TunerStudio.
2. **Tooth logger and trigger scope** in TunerStudio. You can't support new engines
   without seeing their trigger.
3. **VR or Hall trigger inputs chosen in the tune**, using each board's VR conditioners.

*Exit:* the `.msq` files from rusEFI's own example tunes import and run in the simulator.
The tooth log of a stimulated 36-2-2-2 is readable.

*Status (2026-12-15):* the importer carries rusEFI's settings by their names (the
settings-2 page uses rusEFI's field names and labels); rusEFI's example tunes import with
every rusEFI constant of a cefi field carried over except pins and ADC channels (board
specific) and a few retired labels. The tooth and composite logger is in (not yet checked
with a real TunerStudio).

### M2. Trigger library as data (about 60 % of users need a non-generic trigger; about 2 months)

rusEFI implements each trigger as its own code. cefi should describe a trigger as a
**table**:
- the tooth angles on the crank and on the cam (edges included);
- the sync rule: missing-tooth gap, gap ratios, or the cam pattern.

One generic decoder then reads the table, much as the missing-tooth decoder already
works from N and M. Adding a trigger means adding a table and its simulator pattern.

**Started (0.3.1):** the table-driven decoder (`src/core/ce_trigtab.c`). A shape gives
the crank teeth's rising-edge angles over a turn (or a cycle for a cam wheel), optional
cam teeth over 720 deg, and how many gaps to match. The decoder finds sync from the
measured gap ratios, tracks the tooth index, resolves the 720 deg phase from the cam
teeth, and drops sync on a mismatch. Shapes so far: Toyota 36-2, Subaru 36-2-2-2 (EJ
crank, half sync), Subaru 6/7 (needs the cam pattern). Chosen with
`trigger_type = table shape` and `trig_shape`. A place found from the gaps counts only
after a whole repeat has tracked against the table, and the cam phase is decided over a
whole cycle (every cam tooth present, the fewest stray pulses), so a stray crank or cam
edge no longer re-syncs a tooth or 180 deg off. Still open: the missing-tooth wheel as
a table, a per-shape gap tolerance for very slow cranking, faster re-sync under heavy
noise (a clean repeat is needed: 34 teeth on Toyota), and a stray edge at 75-80% of a
6/7 gap, which passes as the tooth and gives up to 3 teeth early before sync drops.

Order, by how common the engines are on rusEFI's boards:
1. 36-2-2-2 (Subaru, some Mazda);
2. VAG 60-2 with a cam;
3. Nissan (VQ, QR, SR);
4. Honda (K, D/B, J);
5. GM (24x/58x, 7x);
6. Ford (EDIS, Coyote);
7. BMW;
8. Hyundai/Kia;
9. Mitsubishi (4G);
10. Toyota (36-2, 2JZ);
11. Mazda (MZR, Skyactiv);
12. Dodge.

Also:
- **odd-fire and V engines** (a per-cylinder TDC table);
- **dual-cam VVT** (intake and exhaust per bank, four cams).

*Exit:* every listed trigger passes the simulator suite, including the stress harness's
noise, step and stall scenarios. The tooth angles come from manufacturer documentation
or measurement (see "Licence" below).

*Status (2026-12-15):* superseded by the port: rusEFI's own trigger shapes and decoder are
translated (100 of 104 types), so the table-driven decoder stays for cefi's own shapes.

### M3. STM32F7 and H7, the Hellen module, more boards (about 50 % of users; 2–3 months)

1. **STM32F7 platform**:
   - clock tree;
   - flash sectors (the 2 MB parts, dual bank);
   - the caches;
   - ADC, USB and CAN differences;
   - the same QEMU and hardware-in-the-loop checks.
2. **Hellen MCU modules** (the original module and mega-module 100/144). Most Hellen,
   uaEFI and AlphaX boards plug a module into a car-specific base board. A module header
   plus a small base-board header covers many boards at once, so the board layer grows
   an "MCU module" level.
3. **Board headers**, in this order:
   - uaEFI, uaEFI121, super-uaEFI;
   - Hellen 121vag, 121nissan, 128, 154hyundai, 88bmw, 81 and the Miata NA6/NA96/NB1/NB2
     boards;
   - AlphaX 2/4/8-channel;
   - microRusEFI;
   - Proteus F7.

   Pin maps come from each board's connector files, as Proteus F4's did. Each board gets
   its board test.
4. **STM32H7** (Proteus H7 and newer modules) after the F7 port. H7 has a different
   peripheral set (FDCAN, new ADC), so it is closer to a new platform.
5. **Per-board .ini** with the board's pin names, so the tune shows "Injector 1 (pin
   A12)" rather than "output 1".

*Exit:*
- every board builds and passes its board test;
- uaEFI and one Hellen board pass the stimulator run on the bench;
- one of them runs a car.

Coverage with M0–M3, cable-throttle installs only: about 30–40 %.

*Status (2026-12-15):* done in software: the STM32F7 and STM32H7 platforms, the Hellen
and alphaX boards, uaEFI, microRusEFI and Proteus F7 / H7 build and pass their board
tests (49 boards). Still to do: the per-board .ini with the board's pin names (item 5;
only the Lua script size gives some boards their own .ini). None has run on the bench.

### M4. Electronic throttle (about 35–50 % of users; 2–3 months)

This is what turns "some" into "most". Each piece is checked against rusEFI's behaviour
and the usual drive-by-wire safety practice:
- pedal and two throttle-position sensors with plausibility checks;
- the H-bridge drivers the boards use;
- PID with feed-forward and an autotune;
- idle through the throttle, and rev limit and traction requests through the throttle;
- a limp mode, and a hard cut when the sensors disagree or the motor current is out of
  range.

Verification:
1. a throttle-body model in the simulator, including the failure cases;
2. a real throttle body on the bench, on its own;
3. a car.

*Exit:* every failure case ends in the safe state in simulation and on the bench.
Coverage after M4: most users, around 60–70 %.

*Status (2026-12-15):* rusEFI's ETB controller, PID, jam detection, limp states and the
redundant sensors are ported and tested against rusEFI's numbers; the 500 Hz task, the
H-bridge pins and the bench checks are still to do.

### M5. The features most installs touch (about 1–2 months)

- stepper idle valves (the driver and its settings are in, `ce_extdev`; the pins of a board are missing);
- dwell vs. rpm;
- multispark;
- long-term fuel trim;
- narrowband closed loop;
- oil and fuel pressure protection;
- 4 GPPWM channels;
- wall wetting;
- staged injection, on boards with more injector drivers than cylinders.

*Exit:* each feature has a simulator test, and its TunerStudio page matches rusEFI's
closely enough that the importer can map it.

*Status (2026-12-15):* each is ported as a library with rusEFI's tests and fields; wall
wetting runs in the engine; the rest are not yet run by the engine.

### M6. CAN integration without Lua (about 20–40 % of plug-and-play installs; 1–2 months)

Most Lua scripts on plug-and-play cars do a few jobs:
- drive the stock instrument cluster;
- answer the body computer;
- read A/C and cruise requests;
- send to a dash.

cefi can cover these with data instead of an interpreter:
1. **CAN messages defined in the tune:** a transmit list and a receive list, each with
   the signals' position, scale and source or target channel. It works like a small DBC
   held in the tune.
2. **Built-in profiles** for the clusters of the cars the Hellen boards plug into: VAG
   PQ35/MQB, BMW E46/E90, Nissan, Hyundai, Honda, GM.
3. A DBC file exported for dashes and loggers.

Whether to add **Lua** (a small optional module) is a decision for later, made with
the M6 profiles in hand. The remaining users are those whose scripts do something the
tables can't.

*Status (2026-12-15):* the decision was to port rusEFI's: Lua 5.4 with rusEFI's bindings
runs in every firmware, and rusEFI's built-in dashes and CAN sensors are in.

### M7. GDI (about 3–8 %; 2 months)

The high-pressure pump control and the GDI injector drivers (the PT2001 chip on the
Power4GDI and 4K-GDI boards). Last, because it serves the fewest users and needs the
most hardware.

*Status (2026-12-15):* rusEFI's HPFP control and the PT2001 driver are ported as
libraries; not run by a platform.

## Total

Roughly **12–17 person-months** to M6. Most users are served after **M4**, about 9–11
months in. Hardware to budget for:
- two STM32F4 dev boards and a logic analyzer;
- a uaEFI and a Hellen board;
- an F7 module;
- an electronic throttle body and pedal;
- the cars the boards plug into, or a friend's.

## Licence

cefi is GPL v3 or later with rusEFI's additional terms, like rusEFI ([LICENSE](../LICENSE)).
Since 2026-12-08 rusEFI's code may be translated into cefi, under the rules in
[PORTING.md](PORTING.md): each translated file names its rusEFI source and commit, and
rusEFI's unit tests come along with their expected values. Releases up to 0.3 were MIT
and contained no rusEFI code. The feature-by-feature gap is in [PARITY.md](PARITY.md).

## How each step lands

Each step lands with:
- the host suite and the strict compiler matrix;
- the same digest on an emulated Cortex-M4;
- a QEMU boot of every board that has a QEMU machine;
- from M0 on, the hardware-in-the-loop comparison.

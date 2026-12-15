# Changelog

## Unreleased: the rusEFI port (port-integ, 2026-12-15)

For anyone running the `rusefi-port` firmware (8641ab5) on a miata-ecus board, or on any
other board.

**Nothing in this release has been tested on real hardware.** Not the engine control, not
the tune upgrade below, not the USB, CAN, SD or bootloader changes, not any board. Every
statement here comes from the host tests, the emulated Cortex-M4 and Cortex-M7 runs and the
QEMU boots (`./build.sh all`). Bench-test it on a stimulator before it goes in a car (README,
"Before it goes in a car"; docs/BENCH.md).

Since 2026-12-08 rusEFI's code is translated into cefi area by area (docs/PORTING.md). This
release merges every ported area. Most of it is libraries: rusEFI's code on the tune, tested
against rusEFI's numbers, but not run by the engine yet (docs/PARITY.md, docs/FEATURES.md).
The list below is what changes for an existing user.

### Your stored tune

- **It loads.** The tune that `rusefi-port` stored (settings 4 KB and the 8 KB second page,
  in sector 11) is read by the new firmware, every field with the value you stored. The new
  fields take rusEFI's defaults, never 0. `tests/test_upgrade.c` checks this with a tune
  stored by 8641ab5's own code: it loads it, compares every field, burns, and loads it
  again across a compaction into the other sector.
- **Renamed fields are migrated** when it loads:
  - `wbo_idx` becomes `canWbo1_reId` (the wideband's CAN id, rusEFI's name);
  - page 1's `fan_on`, `fan_off`, `fan2_on`, `fan2_off` (0.1 C) become `fanOnTemperature`,
    `fanOffTemperature`, `fan2OnTemperature`, `fan2OffTemperature` (whole degrees, rounded
    half away from zero, -40 .. 250 C);
  - the `demo_*` fields are retired;
  - the second tables (`secondVe*`, `secondIgnition*`) start as copies of your primary
    tables, as rusEFI's defaults do.
- **New tune pages.** The settings-2 page grew from 8 KB to 26 KB and moved to TunerStudio
  page 0x0500; the Lua script is page 0x0400, rusEFI's second tables 0x0300, the long-term
  trims 0x0200 and the tooth log offsets 0x0100, as rusEFI numbers them. The signature
  changes, so TunerStudio needs the new `.ini`: it is on the ECU's USB drive, or
  `ini/cefi.ini`. A `.msq` you saved with the old `.ini` should open by constant name
  (bench check A5 in docs/TUNE_LAYOUT.md has not been done); if it does not, run it
  through `msq2cefi`.
- **The tune is stored in two flash sectors** (10 and 11 on the F405, used in turn; a full
  sector is compacted into the other). The first burns are appended to the old store in
  sector 11. **Do not flash `rusefi-port` or older back** without erasing sectors 10 and 11
  first: the older firmware reads sector 11 only and would find an old copy of the tune, or
  refuse the larger settings-2 page and use factory settings.
- Labels follow rusEFI's `.ini` for the fields rusEFI has (for example `yes` / `no`, "Primary
  CAN", the MAP sensor names), so a rusEFI `.msq` imports them.

### Engine behaviour

- **Key-on injector prime follows rusEFI**: it fires `primingDelay` (0.5 s) + 100 ms after
  key-on (it was the driver delay + 50 ms), and not at all without a coolant reading, in
  flood clear, under a fuel cut or while the engine turns. Deviation kept: once per power-up,
  where rusEFI counts key cycles.
- **Radiator fans run rusEFI's FanController**:
  - the relay compares strictly (on above `fanOnTemperature`, off below
    `fanOffTemperature`; cefi used `>=` and `<=`), so the switch points move by one coolant
    count unless you shift them;
  - a broken coolant sensor turns both fans on (cefi turned fan 1 on);
  - **the fans are off while the engine cranks**, also with the A/C on or a failed coolant
    sensor;
  - a fan with PWM enabled drives its duty curve;
  - deviation kept: `fan1AcMode` and `fan2AcMode` default to Relay (rusEFI: Disabled), so
    the A/C still forces both fans.
- **Coil scheduling**: refining a coil's timing cancels only that coil's pending firing. With
  coil on plug and no engine phase yet (no cam, or not seen yet), both coils of a wasted pair
  now fire, as rusEFI's `isTwoWireWasted` does (before, half the cylinders had no spark until
  the cam was seen). An odd cylinder count on coil on plug fires as rusEFI's
  `useOddFireWastedSpark` before the cam is seen.
- **Spin-up** (`isFasterEngineSpinUpEnabled`, on by default as in rusEFI): the first speed
  after a stop gives cranking fuel, advance and dwell at that tooth, and the engine counts as
  cranking while it spins up.
- **Instant rpm** is worked out in the crank interrupt with a rusEFI trigger (rusEFI's code); the outputs
  are unchanged.
- **Cam inputs**: cam inputs 2-4 work where the board has the pins; a connected cam input
  needs a VVT mode. `msq2cefi` drops cams the board does not have, with a note (it used to
  refuse the import).
- **A tune that selects** the MAP cam, two-stroke, a shape without a single sync tooth or
  kick-start cranking now runs it.
- **A critical error stops the engine until a reset**: fuel and spark cut, the output queue
  emptied, bench tests and priming refused, and every auxiliary output off (fuel pump, fans,
  idle, VVT, boost, alternator, A/C, nitrous, generic PWM, sensor heater). On a board with a
  drivers' enable (miata-ecus) the main relay and the check-engine lamp go off too. The
  message is TunerStudio's error answer and the error LED is on.
- **Fault report**: a hard fault, a critical error and the boot count are kept in the backup
  SRAM and reported in the text log at the next start. The warning LED stays lit for the
  whole run after a crash or a watchdog reset; a watchdog reset is reported, not latched
  (rusEFI latches it).
- **Year presets keep the board's calibration**: the MAP and TPS calibration, the CLT / IAT
  thermistor tables and bias resistors, the outputs and the analog scaling survive a preset
  (they were reset to factory). The board switches and the smart chips' settings take the
  board's values.
- **The ignition key input**: a configured `ignitionKeyDigitalPin` takes priority over the
  VIGN input. Not rusEFI's yet: a key-off of any length cuts fuel and spark at once (rusEFI
  ignores one shorter than 0.2 s).

### Lua

- Lua 5.4 and rusEFI's bindings run in every firmware, in slices of the 1 ms loop; the script
  is TunerStudio page 0x0400. Several setters are stored only (docs/PARITY.md, "Lua").
- With a script, its timing applies on top of the limiter, nitrous and launch retards, and
  its fuel add and multiplier do not pass through wall wetting.
- The `Pid` and `IndustrialPid` classes run on the core's port of rusEFI's PID (`ce_fpid`).

### TunerStudio, USB, CAN, logging

- **TunerStudio protocol**: an unknown command drops the link's sync, as rusEFI does; in sync
  an error is exactly one 7-byte answer, out of sync nothing; 'C' answers underrun 0x80;
  commands not ported answer 0x83; a long answer goes out in pieces; the output channel block
  is 1536 bytes. New commands: 'L' (bootloader), 'Z' (real-time clock), system buttons for
  Lua reset, the bootloader, the wideband update, the SD card as a USB drive, removing flash
  write protection. A tune write on one channel is visible on every channel.
- **The USB device is composite** (serial and mass storage, class 0xEF, `bcdDevice` 2.00).
  Drive 0 is the `.ini`, drive 1 the SD card. **With `isSdCardEnabled` the PC has the card
  whenever USB is connected** and `alwaysWriteSdCard` is off (rusEFI's defaults): the SD log
  stops while a laptop is plugged in, and a new file starts when the cable is pulled. Set
  `alwaysWriteSdCard` to keep logging with a laptop connected.
- **SD logging**: `sdLoggerMode` defaults to full MLG (rusEFI: off); the page-1 `sd_log` switch
  still gates the log; the log rate defaults to rusEFI's 50 Hz (cefi ran 20 Hz). Log file
  numbers are shared with the tooth logs. The SD card start-up reads the card's CSD.
- **Tooth and composite logger** in TunerStudio and on the SD card (not checked with a real
  TunerStudio).
- **OBD-II mode 01 uses rusEFI's PIDs and formulas**: 01, 03-06, 08, 0B-11, 24, 42, 52, 5C, 5E
  and the bitmaps (PID 00 answers 0xBD3F8001, was 0x1C3E8001). PID 04 load is the fuel load
  (was MAP / baro). Oil temperature and fuel rate read 0. Requests shorter than 3 bytes are
  ignored.
- **CAN**: rusEFI's CAN core runs (`ce_canio`): baud rates, listen modes, read and write enable
  are tune fields. In a firmware with the bootloader or TunerStudio over CAN the CAN
  peripheral runs while `can_on` is off (only those frames are sent). The broadcast is sent
  five times slower while a TunerStudio session over CAN is open. rusEFI's dashes and the CAN
  sniffer are available. With `consumeObdSensors` the board's rpm, coolant, IAT and TPS give
  way to the OBD ones.
- **One receiver for the CAN wideband and the AEM EGT kit** (`ce_rcan`); the wideband
  firmware update over CAN pads the last block with 0xFF (was 0x00).
- **The text console** (TunerStudio's 'E' and 'G'): rusEFI's command registry; `set` / `get`
  work on every tune field by its `.ini` name; `reset`, `hard_fault` and the burn are refused
  with the engine running.

### Platform

- The real-time clock is started at boot on every board (on the internal LSI; a first start
  may reset the backup domain); the time is the channel `rtcUnixEpochTime`, set with the 'Z'
  pair. Log file names do not use it yet.
- The brown-out level is programmed only on boards that ask (`BOARD_BOR_LEVEL`); miata-ecus
  does not.
- The F405 linker script has a CCM region; the Lua heap is in SRAM and CCM.
- The alphaX F4 boards drive their pull-up and pull-down switches from the tune (they were left
  floating). The F7 and H7 DFU hand-over points VTOR at the ST ROM's table before the jump.
- New platforms and boards: STM32F7, STM32H7, AT32F435; 49 boards in all (docs/BOARDS.md).
  The F7 boards with board ID pins spend about 0.4 s at start detecting the ID.
- Optional OpenBLT bootloader builds (`BLT=1`); an ordinary build is unchanged and starts at
  0x08000000.

### Tools

- `msq2cefi` reads rusEFI's settings by their names on the settings-2 page, converts imperial
  units, notes two-stroke and dropped cam inputs, and migrates `wbo_idx` and the page-1 fan
  thresholds of an old cefi `.msq`.
- `./build.sh strict` builds with `-fsanitize=float-divide-by-zero`; `./build.sh test` runs the
  `.ini` checker (`tests/ini_test.sh`).

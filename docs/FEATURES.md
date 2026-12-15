# cefi and rusEFI, feature by feature

What rusEFI offers, and what cefi does about it (first written for the miata-ecus board;
docs/BOARDS.md for the others). **Done** means
implemented, run by the engine and covered by the tests (host and emulated Cortex-M4 and
Cortex-M7). **Library** means rusEFI's code is ported and tested against rusEFI's numbers,
its settings are on the tune, but no platform runs it yet (docs/PARITY.md, the "Library"
column). Nothing here has run on a real engine yet; see the README's "Before it goes in a
car".

**Not applicable** means the board or the cars have no hardware for it. **Not done** is
a gap someone could fill.

## Fuel

| rusEFI | cefi | Notes |
|---|---|---|
| Speed density | Done | VE(rpm, load) 16×16, IAT, displacement, injector flow |
| Alpha-N | Done | `load_mode`: TPS is the load axis; air at barometric pressure |
| MAF | Done | 16-point voltage→g/s curve on AUX3 |
| Lambda target table | Done | 8×8 |
| Warm-up, after-start, cranking fuel | Done | ASE fades out over `ase_time` |
| Flood clear | Done | No cranking fuel above `flood_tps` |
| Priming pulse at key-on | Done | Pulse length vs. coolant |
| Acceleration enrichment | Done (TPS) | TPS-rate curve, decaying over `ae_time`; rusEFI's wall-wetting (tau/beta) model too (below). rusEFI's MAP-based AE is **not done** |
| Wall wetting (tau/beta) | Done | rusEFI's model, simple or CLT/MAP tables (`ww_*`); off by default; the film is updated once per engine cycle |
| Charge temperature model | Done | rusEFI's RPM+TPS, air-flow interpolation or table modes (`tchg_*`); off by default (charge temperature = IAT); msq2cefi turns it on for rusEFI tunes |
| IAT fuel correction curve | Done | 8 points (`iat_fuel_*`); off by default |
| Injector small-pulse correction | Done | rusEFI's polynomial or Ford dual-slope model (`inj_nl_*`) |
| WOT enrichment | Done | AFR adder over time at wide-open throttle (`wot_*`) |
| Separate idle VE table | Done | 4×4, blended in by TPS as rusEFI (`ve_idle_*`) |
| Cranking fuel vs. TPS | Done | Multiplier curve (`crank_tps_*`) |
| Fuel consumption / trip computer | Done | Output channels: fuel rate and used, distance, run and ignition-on time (rusEFI trip_odometer); not kept across power cycles |
| Injector dead time vs. battery | Done | |
| Injector phase (end angle) table | Done | 8×8 |
| Per-cylinder fuel trim | Done | |
| Closed-loop short-term trim | Done | Idle / cruise / power regions, each with its own limits |
| Long-term fuel trim | Library | rusEFI's learning (`ce_ltft`, the `ltft_*` fields); the trims are TunerStudio page 0x0200, stored when the engine stops; the engine does not learn yet |
| Overrun fuel cut (DFCO) | Done | Delay, rpm hysteresis, TPS/MAP/coolant conditions |
| Flex fuel | Done | Stoichiometry blend, extra timing, cranking fuel vs. ethanol |
| Returnless-rail compensation | Done | Assumes a fixed regulator pressure, since there is no fuel-pressure sensor input |
| Fuel pressure sensor | Done (reading) | rusEFI's low / high pressure sensors (`lowPressureFuel_*`, `highPressureFuel_*`) read on any of the ten analog inputs with `sens_en`; logged (`sens_fuel_low`, `sens_fuel_high`); no fuel logic uses them yet |
| MAP sensor failure fallback | Done | MAP estimated from TPS and rpm (8×8 table) |
| Barometric correction | Done | Barometer from the MAP sensor with the engine stopped; rusEFI's baro × rpm correction table too (`baro_corr_*`, off by default) |
| Staged / secondary injectors | Library | rusEFI's stage-2 model and fraction table are on the tune; the miata-ecus board has four injector drivers only |

## Ignition

| rusEFI | cefi | Notes |
|---|---|---|
| Advance table | Done | 16×16 |
| IAT and coolant timing corrections | Done | |
| Idle timing control | Done | Proportional, clamped |
| Dwell vs. battery, cranking dwell, max dwell | Done | |
| Per-cylinder timing trim | Done | |
| Knock retard per cylinder | Done | See Knock |
| Fixed timing (for a timing light) | Done | `timing_mode` |
| Soft rev limit (retard below the limit) | Done | |
| Wasted spark / coil on plug / distributor | Done | 1–12 cylinders, any firing order; COP after 720° sync |
| Multispark | Library | rusEFI's multispark (`ce_igx`, `multispark*` fields) |
| Dwell vs. rpm table | Library | The engine uses dwell vs. battery; rusEFI's `sparkDwell*` table and voltage correction are in `ce_igx` |

## Limits and protections

| rusEFI | cefi | Notes |
|---|---|---|
| Rev limiter: fuel, spark or both | Done | |
| Coolant-based rev limit | Done | 8-point curve |
| Overboost cut | Done | |
| Lean protection | Done | Cut above an rpm/MAP/TPS window when lambda is too lean for too long; resets when the throttle closes |
| Launch control | Done | Clutch + speed + TPS; spark cut above the launch rpm; fixed launch timing |
| Flat shift / no-lift shift | Done | Spark cut above `nls_rpm` with the clutch in at speed |
| Oil pressure protection | Library | rusEFI's limp manager (`ce_limp`) with the oil-pressure checks; the board has no oil-pressure input (an AUX input could read one) |
| Watchdog, safe outputs on fault | Done | |

## Idle

| rusEFI | cefi | Notes |
|---|---|---|
| Open-loop position vs. coolant | Done | |
| Closed-loop PID on rpm | Done | Within a window above target; with integral clamp |
| Cranking position and taper to running | Done | |
| A/C and fan bumps (air and target rpm) | Done | |
| Coasting (dashpot) minimum position | Done | |
| Stepper idle valves | Library | rusEFI's stepper (`ce_stepper`, all of its fields); no platform drives the pins yet. Miatas use a PWM valve |

## Actuators and outputs

Each auxiliary pin (IACV, VVT, BOOST, ALT, FP, MAINRLY, AC, FAN, CEL, LS7) can be assigned
any function, as rusEFI's pin assignments do.

| rusEFI | cefi | Notes |
|---|---|---|
| VVT closed loop | Done | NB2 OCV: PID on the measured cam phase (from the NB cam pattern, or from the rusEFI cam decoder with a rusEFI trigger) |
| Boost control | Done | Open loop (duty table) or closed loop (target table + PID) |
| Alternator control | Done | PID on battery voltage (NB) |
| Fans 1 and 2 | Done | rusEFI's FanController: strict thresholds with hysteresis, PWM curve with soft start, off at speed or when stopped, A/C relay and pressure modes; both on with the A/C or if the coolant sensor fails; off while cranking |
| A/C compressor | Done | Delay, rpm/TPS/coolant cut-outs |
| Fuel pump, main relay, check-engine lamp | Done | Main relay held after key-off on 2003–05 (ignition sense) |
| Tachometer output | Done | A pulse per spark |
| O2 heater | Done | On while the engine turns |
| Generic PWM (GPPWM) | Done (2 channels) | Table vs. rpm and MAP/TPS/coolant/IAT/speed. Use them for VICS, purge and the like. rusEFI's 4 channels with 35 axis sources are a library on the tune (`gppwm1..4`) |
| Nitrous | Done | Arming input, TPS/rpm/coolant window, fuel enrichment, retard |
| Bench test | Done | Injectors, coils, tach and every auxiliary pin, from TunerStudio |
| Electronic throttle (ETB) | Library | rusEFI's controller, PID, jam detection and limp (`ce_etb`, tested against rusEFI's numbers); no platform runs the 500 Hz task or drives an H-bridge yet. The Miata has a cable throttle |
| GDI / high-pressure pump | Library | rusEFI's HPFP control, the MC33816 / PT2001 driver and the CAN GDI module; not run by a platform |
| Starter control, water/aux injection | Not applicable | No outputs for them |

## Sensors and inputs

| rusEFI | cefi | Notes |
|---|---|---|
| Coolant / IAT | Done | 16-point voltage→temperature curves (rusEFI uses Steinhart–Hart from three points) |
| MAP, TPS, battery, ignition feed | Done | |
| Vehicle speed | Done | |
| Flex fuel sensor | Done | 50–150 Hz; out-of-range flagged, last good value kept |
| On-board wideband over CAN (rusEFI wideband protocol) | Done | Lambda, temperature, status; the ECU sends battery voltage and heater permission (once past cranking, as rusEFI) |
| Analog wideband (0–5 V) | Done | Linear calibration |
| Narrowband O2 for closed loop | Not done | rusEFI has none either: its closed loop needs a wideband (`ego.cpp` builds linear curves only) |
| Knock sensor | Done | ADC3 window per cylinder, Goertzel at the knock frequency, per-rpm threshold |
| A/C switch, clutch switch, nitrous arming | Done | Configurable polarity |
| NB cam phase | Done | Measured for VVT. With a rusEFI trigger, every rusEFI cam type (`vvt_cam_*`, ce_tcam.c) on the one cam input: engine phase and VVT position |
| Three AUX linear inputs | Done | Logged and shown; no logic uses them |
| rusEFI sensor layer (`sens_en`) | Done | rusEFI's sensor framework (registry with timeouts, converters, SensorChecker) and presets run in the 1 kHz loop from the engine's ADC counts, off by default. Per input: MAP (all 16 `map_sensor_type` presets, custom), dedicated barometer, eight thermistors (`clt`, `iat`, oil, fuel, ambient, compressor discharge, two aux) with three-point Steinhart-Hart, oil / fuel / A-C pressure, four aux linear, eight aux analog, fuel level (table), analog wideband with the BPSX / Innovate / 14Point7 / PLX / AEM presets and two channels, TPS 1/2 with primary / secondary redundancy, Ford redundant TPS and smoothing, accelerator pedal (primary / secondary), wastegate and idle position, vehicle speed. Field names are rusEFI's; channel `n` is the engine's analog input `n` (1 VBAT ... 10 AUX3, 0 = not used). `sens_use_map/clt/iat/tps/lambda/vss` let the library replace the engine's own reading while it is valid. Readings in the `sens_*` output channels. Not wired: fast (per-cylinder) MAP, turbo / input / output shaft speed (no input pins), flex (needs both edges). The SENT throttle and fuel pressure, the MAX3185x EGT chips and the LPS2x barometer feed the same registry through `ce_extdev` (docs/HWDRIVERS.md); no board has them wired yet |

## Communication and tools

| rusEFI | cefi | Notes |
|---|---|---|
| TunerStudio (msEnvelope protocol) | Done | Live edits only once the whole tune checks out |
| Presets for each car | Done | NA6, NA8 94–95, NA8 96–97, NB1, NB2 01–02, NB2 03–05 |
| Stored tune and firmware updates | Done | The tune pages ([TUNE_LAYOUT.md](TUNE_LAYOUT.md)): settings 4 KB, settings-2 26 KB, the Lua script, rusEFI's second tables and the long-term trims, each saved in flash as its own CRC-checked record in two sectors used in turn (a full sector is compacted into the other). A bad record falls back to the previous one, and a tune stored by an older cefi loads: missing fields take their defaults, renamed ones are migrated (tests/test_upgrade.c loads a tune stored by the rusefi-port firmware, checks every field, burns and reloads). The tune records its page layout (`tune_layout`) and revision and the last year button (`year_preset`). A tune from another layout, or one failing its checks, is not used: the ECU starts on the factory tune with that car's year preset, and shows "defaults" and "tune bad" |
| Reboot / reboot to DFU from TunerStudio | Done | |
| SD card logging (MLG) | Done | 20 Hz, every output channel; FAT32 card; new file per power-up |
| CAN broadcast | Done | rusEFI's "verbose" frames from `can_base` (0x200): 12 frames at 20 Hz. rusEFI's dashes (BMW E46 / E90, Haltech, Fiat, VAG, RX-8, W202, Nissan, Hyundai, Honda, AiM, MegaSquirt), the CAN sniffer and TunerStudio over CAN |
| OBD-II mode 01 | Done | rusEFI's 17 PIDs and its answers (`ce_obd`) |
| Wideband firmware update | Done | Over the board's UART to the F103's ROM bootloader, with read-back verify; the image is built in with `WBO_IMAGE=` |
| Tooth / composite logger | Partial | TunerStudio's tooth and composite logs and the SD card modes; not yet checked with a real TunerStudio |
| USB mass storage (the .ini and the SD card as USB drives) | Done | The PC has the card while USB is connected, unless "Always write the card" is set; not tried on hardware |
| Lua scripting | Partial | rusEFI's interpreter (Lua 5.4.8, 32-bit integers and floats) and its bindings run in every firmware, in slices of the 1 ms loop; the script is tuner page 3, its settings, curves and tables are tune fields. Several actuator setters are stored only (idle, ETB, boost, PWM, DAC): see docs/PARITY.md, "Lua" |
| Text console, engine sniffer, trigger simulator | Partial | rusEFI's console (set / get, showconfig, reset, the F4's commands); the engine sniffer and logic analyzer are libraries (not wired); the trigger simulator runs on the stimulus board image |
| Multiple tunes / table switching / blending | Library | rusEFI's second VE / ignition tables (page 0x0300, byte for byte `page4_s`) and the 14 blend instances are on the tune; the engine does not use them yet |
| Real-time clock | Partial | F4 and AT32F435, on the internal low-speed clock: the output channel `rtcUnixEpochTime`, set by a command pair ([HWMISC.md](HWMISC.md)); log files still carry a fixed date |
| Missing-tooth trigger wheels | Done | N-M on crank or cam, optional one-tooth cam; three table shapes too (Toyota 36-2, Subaru 36-2-2-2, Subaru 6/7; `ce_trigtab.c`, not yet mapped by msq2cefi); the rest of rusEFI's per docs/PARITY.md |
| All of rusEFI's trigger shapes (104 types) | Done (100 of 104) | `trigger_type` = rusEFI, `trig_rusefi` = rusEFI's type number: rusEFI's shape and decoder (`ce_tw.c`, `ce_tws_*.c`, `ce_tdec.c`, on the engine through `ce_trigrf.c`), with rusEFI's cam side for engine phase (`ce_tcam.c`). Types 1-103 checked byte for byte against rusEFI's own trigger export, and 53 real-engine captures replayed against rusEFI's results (`./build.sh test`). Crank-only shapes run wasted spark until the cam gives the phase; symmetrical ones (NB2 crank, Nissan VQ, 4G63 crank, ...) need a cam input. Not run: two-stroke (Arctic Cat) and three shapes with no single sync tooth. The Miata NA and NB default to cefi's own decoders |
| Other boards | Started | 49 boards on the STM32F4, STM32F7, STM32H7 and AT32F435: miata-ecus, rusEFI's Proteus, Hellen, alphaX, uaEFI, microRusEFI and others, each with rusEFI's pin-out and defaults (docs/BOARDS.md); none of them has run cefi on hardware |
- Transmission control library (tcu area on the tune, rusEFI's controllers and their tests) and the engine's 20 Hz step; the radiator fans are rusEFI's FanController.

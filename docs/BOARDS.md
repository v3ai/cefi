# Boards

A board is one header, `src/boards/<name>/board.h`. Build it with
`BOARD=<name> ./build.sh fw`. The output goes to `build/fw/<name>/`. All boards share the
STM32F4 platform code in `src/plat/stm32f4/`. `board_cfg.h` lists what a header must
define and what it may leave out.

As in rusEFI, outputs are assigned in the tune, not in the firmware. The board lists its
switchable outputs, which the tune numbers 1..n. Each job gets one of those numbers:
- each cylinder's injector (`inj_pin`) and coil (`ign_pin`), set under Settings →
  Injector outputs / Coil outputs;
- each auxiliary slot (`pin_iacv` … `pin_ls7`), whose job is chosen by its `out_*`
  setting;
- the tach (`pin_tach`).

0 means not connected. The tune check refuses one output with two jobs. Two injectors
may share an output (paired wiring), and so may two coils.

The crystal is measured at start-up against the internal 16 MHz oscillator, as rusEFI
does, so a board's crystal frequency does not need to be known. `BOARD_HSE_HZ` is only
used if that measurement fails.

## miata-ecus (`BOARD=miata-ecus`, the default)

STM32F405VG (F407VG up to rev 0.11). Pin map from the miata-ecus repository.

| Output | Pin | Default job |
|---|---|---|
| 1–4 | INJ1–4 | injectors 1–4 |
| 5–8 | IGN1–4 | coils (stock harness: cylinder 1 → 5, 2 → 7, 3 → 6, 4 → 8) |
| 9 | IACV | idle valve slot |
| 10 | VVT | VVT slot |
| 11 | BOOST | boost slot |
| 12 | ALT | alternator slot |
| 13 | FP | fuel pump |
| 14 | MAIN RELAY | main relay |
| 15 | A/C | A/C clutch |
| 16 | FAN | fan |
| 17 | CEL | check-engine lamp |
| 18 | TACH | tach |
| 19 | LS7 | spare slot |

Inputs: crank HALL1 (PE7), cam HALL2 (PE8), VSS (PE9), flex (PC6), A/C and clutch
switches, nitrous switch. Also knock on ADC3, CAN2, SD on SPI2, and the on-board wideband
on USART3, which cefi can reflash.

## Proteus, F4 (`BOARD=proteus-f4`)

Pin map from rusEFI's `proteus_meta.h` and connector files (see the header for the exact
sources). rusEFI builds the F4 Proteus for an STM32F429; cefi stays within the F405's 1 MB
flash and 128 KB RAM, so either part works. **Not yet run on a Proteus.**

| Output | Proteus pin | Default job |
|---|---|---|
| 1–12 | low side 1–12 | injector n on low side n |
| 10, 11, 12 | low side 10, 11, 12 | fuel pump, fan, main relay (rusEFI's defaults; injectors 10–12 if you need them instead) |
| 13–16 | low side 13–16 | idle, VVT, boost, alternator (cefi's choice) |
| 17–28 | ignition 1–12 | coil n on ignition n |
| 29–32 | high side 1–4 | none |

With 10 or more cylinders, move the fuel pump, fan and main relay off low sides 10–12
first; the tune check refuses the clash.

Inputs:
- trigger on Digital 1 (PC6), cam on Digital 2 (PE11), VSS on Digital 3 (PE12);
- cefi's choices: flex on Digital 5, clutch on Digital 4, A/C on Digital 6;
- knock 1 on ADC3 (PF4).

Peripherals: CAN1 (PD0/PD1) and SD on SPI3. The VR conditioners (PE7/PE8) are not used
yet. Sensor inputs follow rusEFI's defaults: MAP AV1, TPS AV2, CLT AT3, IAT AT2, AFR
AV10, battery on its own divider (9.2).

## Hellen boards, uaEFI and Frankenso (rusEFI's STM32F4 boards)

One header each, translated from rusEFI's own board files at 4185dc5 (`board_configuration.cpp`,
the connector `.yaml` files, the Hellen module headers `hellen_meta.h`, `hellen_mm100_meta.h`,
`hellen_original_mcu_meta.h`, `hellen_mm64_meta.h`, `hellen_logic.h`): the header's comment names
the files. Every output of the connector that is a plain MCU pin is listed (at most 32), in the
order injectors, coils, the jobs rusEFI gives a default pin, then the spare outputs; the header
comment lists each with its number. Not run on any of these boards yet.

| `BOARD=` | rusEFI | module / MCU pins |
|---|---|---|
| `uaefi` | hellen/uaefi (+ uaefi121/mega-uaefi.cpp) | mega-mcu100, 6 injectors, 6 coils |
| `uaefi121` | hellen/uaefi121 | mega-mcu100 (CAN2, SD on SPI1 with MOSI PA7) |
| `hellen-alphax-2chan`, `-4chan`, `-8chan`, `-8chan-reva` | hellen/alphax-* (F4 builds) | 144 / mega-144 |
| `hellen-112-17` | hellen/hellen-112-17 | mega-mcu100 |
| `hellen-honda-k` | hellen/hellen-honda-k | mega-144 |
| `hellen121nissan`, `hellen88bmw`, `hellen154hyundai`, `hellen-gm-e67` | hellen/<same> | 144 |
| `hellen121vag`, `hellen128`, `hellen81` | hellen/<same> | original MCU 176 |
| `hellen-miata-na6`, `-na96`, `-nb1`, `-nb2` | hellen/hellenMiata* | 176 (NA6, NB2), 144 (NA96, NB1); the factory tune is the matching cefi year preset |
| `hellen-small-can-board` | hellen/small-can-board | mega-mcu64, CAN I/O only: no trigger inputs, 4 outputs |
| `frankenso-na6` | frankenso_na6 (+ engines/custom_engine.cpp, f407-discovery) | STM32F407 Discovery + Frankenso, NA6 harness |

What the Hellen headers share (`src/plat/stm32f4/hellen.h`): 4.7k/4.7k input divider (x2.0),
battery 33k/6.8k, 3.3 V reference, CLT/IAT thermistors on the board's pull-up (4700 ohm, 2700 on
some boards; one NTC curve for both sensors, see the header), LEDs that light when the pin is low
(`BOARD_LEDS_INVERTED`, rusEFI's `LED_PIN_MODE OM_INVERTED`), the crank on the VR input PB1 and
the cam on PA6, software knock on ADC3 (PF7, or PA2 on the 100-pin modules).

Not done: `alphax-silver`, `alphax-silver-revA` (injectors are TLE9104 outputs), `microrusefi`
(TLE8888 does injectors, coils and watchdogs), and every F7/H7 board. They need those driver
chips first.

## Engine types (rusEFI `engine_type`)

`ce_etype_apply(&cfg, engine_type)` (`src/core/ce_etype.c`) fills the tune from rusEFI's engine
preset of that number: rusEFI's base engine plus what the preset's function sets, for the fields
cefi has (cylinders, displacement, firing order, trigger shape and offset, ignition and injection
mode, injector flow, rpm limit, cranking rpm, load model, first cam mode and offset, MAP
calibration, fan temperatures). The board's outputs and analog scaling are kept. The file lists,
per preset, the rusEFI settings cefi's tune has no field for (`ce_etype_unmapped`). Four presets
keep rusEFI's trigger although cefi's decoder refuses it (`ce_cfg_check` says why): Ford inline 6
(6 teeth, none missing), GM SBC (8 teeth on the cam), GY6 (one cylinder), Honda K (syncs on the
exhaust cam).

## Adding a board

1. Copy a header to `src/boards/<name>/board.h` and fill it in from the board's own
   source: schematic, pin map, or its rusEFI `board_configuration.cpp` and connector
   `.yaml` files. Say where each fact came from.
2. Add `tests/test_board_<name>.c`, like the existing two, and register it in
   `tests/main.c` and `tests/t.h`. It checks the board's factory tune and that no pin is
   listed twice.
3. Run `./build.sh test` and `./build.sh boards`.

Boards on other MCU families (STM32F7, H7) need their own `src/plat/` directory. See
docs/ROADMAP.md.

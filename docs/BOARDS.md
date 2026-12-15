# Boards

A board is one header, `src/boards/<name>/board.h`. Build it with
`BOARD=<name> ./build.sh fw`. The output goes to `build/fw/<name>/`. The main program in
`src/plat/stm32common/` is the same for every board. The chip code is the STM32F4's in
`src/plat/stm32f4/`, unless the board has a `plat` file: one line names the platform directory, and an
optional second line the chip variant (`f746`, `h723`). `proteus-f7` builds that way on the STM32F767 platform in
`src/plat/stm32f7/`; `proteus-h7`, `atlas`, `uaefi-h7` and `hellen81` on the STM32H7 platform in
`src/plat/stm32h7/` (docs/STM32H7.md); `at_start_f435` and `m74_9` on the Artery AT32F435
platform in `src/plat/at32f435/` (docs/AT32F435.md). Each platform's `board_cfg.h` lists what a header must define and what it
may leave out.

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

Peripherals: CAN1 (PD0/PD1) and SD on SPI3. Software knock is on in the factory tune (rusEFI's
Proteus default). For a VR crank sensor build `BOARD=proteus-f4-vr`: the same board with crank on
VR 1 (PE7) and cam on VR 2 (PE8), the conditioners' outputs. Not done: ETB (TLE9201 on
PD8..PD13), CAN2 (PB12/PB13), barometer (LPS25 on PB10/PB11). Sensor inputs follow rusEFI's defaults: MAP AV1, TPS AV2, CLT AT3, IAT AT2, AFR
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
| `hellen121vag`, `hellen128` | hellen/<same> | original MCU 176 |
| `hellen-miata-na6`, `-na96`, `-nb1`, `-nb2` | hellen/hellenMiata* | 176 (NA6, NB2), 144 (NA96, NB1); the factory tune is the matching cefi year preset |
| `hellen-small-can-board` | hellen/small-can-board | mega-mcu64, CAN I/O only: no trigger inputs, 4 outputs |
| `microrusefi-f4` | microrusefi (mre_f4) | STM32F4 with a TLE8888 on SPI1: injectors, coil pre-drivers, idle, GP outputs |
| `microrusefi-legacy-f4` | microrusefi (mre-legacy_f4) | the same with a W25Q settings flash on SPI2 (not used by cefi) instead of the SD card |
| `alphax-silver`, `alphax-silver-reva` | hellen/alphax-silver, alphax-silver-revA | mega-mcu100 with three / two TLE9104 on SPI3 |
| `frankenso-na6` | frankenso_na6 (+ engines/custom_engine.cpp, f407-discovery) | STM32F407 Discovery + Frankenso, NA6 harness |

What the Hellen headers share (`src/plat/stm32f4/hellen.h`): 4.7k/4.7k input divider (x2.0),
battery 33k/6.8k, 3.3 V reference, CLT/IAT thermistors on the board's pull-up (4700 ohm, 2700 on
some boards; one NTC curve for both sensors, see the header), LEDs that light when the pin is low
(`BOARD_LEDS_INVERTED`, rusEFI's `LED_PIN_MODE OM_INVERTED`), software knock on ADC3 (PF7, or PA2
on the 100-pin modules). The trigger pins differ by board: crank PB1 and cam PA6 on the 176-pin
Hellen modules (121vag, 121nissan, 88bmw, 128, NB1/NB2, alphax-2chan; NA6 and NA96 swap
them: crank PA6, cam PB1), PE1 on uaEFI and uaEFI121, PF9/PF8 on Honda K, PF4/PF5 on the Hyundai
(revisions C and D), PF4/PF6 on GM E67, PA10 on the alphax 8chan boards; each header names the
rusEFI pin it was taken from.

Power enable: the Hellen mega-module boards switch the board's power management with a pin that
rusEFI drives high at start-up (`setHellenMegaEnPin()`: PE10, MM64_GP1 = PC13 on the small CAN board,
PG14 on alphax 8chan rev A). `PIN_PWR_EN` in the header; `hw_init` drives it high. The alphax 2chan
and 4chan boards are the mega-module revisions only (2chan rev E and later, 4chan rev G and later):
rusEFI decides at run time from the board ID, and drives H144_OUT_IO3 (PG14) on the older ones;
cefi drives PE10, which is another module pin there.

Smart driver chips: a board that has them lists them as data (`BOARD_CHIPS`, `BOARD_SMART_OUTS`,
`src/boards/shared/smart.h`): the SPI bus and chip selects, the enable and reset pins, the MCU pins
wired to the chips' direct inputs, and which output number is which channel. `src/plat/stm32f4/chips.c`
runs the drivers (`src/core/ce_chips.h`) from that: they set the chips up, serve their watchdogs and read
their diagnostics from the 1 kHz loop, as rusEFI's driver threads do. An output with a direct input is
switched by its pin; one without (the microRusEFI's GP out 3 and 4) by an SPI frame of the next
millisecond. **The TLE9104's inputs are active low** (rusEFI `tle9104.cpp`): its pins are high from reset and
the platform inverts those outputs, so in the tune every output is "on = 1". The TLE8888's ignition and
injector enables stay low until its driver has set it up. The header's `CE_CHIPS_*` lines give the size of
`ce_chips` (`build.sh` reads them). Not run on these boards yet.

The alphaX Silver's board switches (temperature pull-ups, tach pull-up voltage, Hall pull-ups) are rusEFI's
`boardUseTempPullUp`, `boardSelTachPullUp` and `boardEnHall*PullUp` (Chips menu), driven by
`BOARD_CONTROLS` in the board header when a checked tune is taken over. The alphaX 2chan, 4chan and 8chan rev A
switch their CLT / IAT pull-ups the same way (`boardUseTempPullUp` on H144_OUT_IO4, PG5, high from reset as
rusEFI's default), and the alphaX 8chan (MM176) on MM176_OUT_IO12 (PA8); their other switches (tach, crank, cam,
Hall, flex, 2-step and digital input pull-ups / pull-downs) are driven too, on the pins of rusEFI's board files. On the
4chan the D2 pull-down shares its pin with output 21 (OUT_IO13, PG6): it follows its bit while output 21 has no job
(none in the factory tune), and an output with a job keeps the pin, as on the F7 build.
A year preset (the preset button) sets the board's switches and its smart chip settings (the chips area) back to
the board's values, as rusEFI's reset re-applies the board's defaults, so a user's edit of them is undone; it keeps
the board's pins and calibration as they are (a cefi behaviour: rusEFI's reset would put those back too).

The microRusEFI's TLE8888 direct inputs: the board's `io[0..3]` are IN1..IN4 (the injectors) and `io[4..7]`
the remappable IN9..IN12 (PE10..PE7), which the driver numbers 8..11 after the ignition inputs IN5..IN8 (rusEFI's
`direct_gpio[]`); `CHIP_WIRE_FILL` (`shared/smart.h`) makes that mapping for `chips.c` and the host check, so
the chip maps them to OUT5, OUT6, OUT21 and OUT22 (`InConfig` 0, 1, 16, 17).

Not done: the VR threshold pins of the Hellen boards (`vrThreshold`), their LPS25 barometer and
accelerometer, and the ETB bridges (`BOARD_ETBS` names the microRusEFI's).

## Engine types (rusEFI `engine_type`)

`ce_etype_apply(&cfg, engine_type, board, pullup)` (`src/core/ce_etype.c`) fills the tune from rusEFI's
engine preset of that number, in the order of rusEFI's `resetConfigurationExt()`:

1. the base engine: the reset tune and rusEFI's `setDefaultEngineConfiguration()` values (2 L
   inline 4, 60-2, one coil, sequential, 200 cc/min, 7000 rpm, cranking 550 rpm, fan 92/88 C,
   knock off);
2. the board's own settings (`BOARD_TUNE_BOARD`: pins, analog front end, MAP/TPS/thermistor
   calibration, and whatever rusEFI's `setBoardDefaultConfiguration()` sets: knock, fan, cranking
   rpm, load model, injector flow, ...). A board whose rusEFI configuration calls an engine
   function (the GM E67's `setGmLs4()`) calls `ce_etype_preset()` here; the Hellen Miata boards
   set no car (their factory tune, `BOARD_TUNE_DEFAULTS`, adds the year preset after the board);
3. what the preset's function sets, for the fields cefi has (cylinders, displacement, firing order,
   trigger shape and offset, ignition and injection mode, injector flow, rpm limit, cranking rpm,
   advance and dwell, load model, first cam mode and offset, MAP and TPS calibration, thermistor
   curves, fixed rail pressure, fan temperatures, software knock, and the settings of tune pages 2
   and 4: throttle and pedal calibration, ETB, idle, cranking, injector dead time, GDI, gears, VSS,
   CAN, wall wetting, transmission, general purpose PWM, `ce_etype_p2.c`). Each preset row carries the set
   of fields its rusEFI function assigns, found with a rusEFI harness that poisons the fields
   between the base engine and `applyEngineType` (tests/test_etype.c asserts it for every preset):
   an assignment wins over the board even when it equals the base (`setHondaObd1`,
   `setFordAspireEngineConfiguration`, `setVwAba` and `setEngineBMW_M73_microRusEfi` set one coil;
   the Neon 2003 sets fan 92/89), and a field the function does not assign keeps what the base and
   the board made (`setVag_5_cyl` sets cylinders, displacement and firing order only, so on a
   uaEFI the board's MAP line stays; type 91 leaves the GM E67's LS4 as it is).

Thermistor curves: a preset names a sensor by three temperature/resistance points, cefi's tables
are voltages at the pin, so the board's pull-up matters. rusEFI forces the pull-up of the board
after every load (Hellen and uaEFI 4700 ohm, hellen88bmw/hellen128 and Proteus 2700), so the
preset's curve runs with that. Each board header says it in `BOARD_NTC_PULLUP`
(`ce_etype_apply`'s last argument; 0 = the board forces none, as Frankenso and miata-ecus: the
preset's own pull-up is used, else 2700). The tables are computed when the preset is applied from
the curve's resistances (committed in `ce_etype.c`).

Board differences that are not mapped: the GM LS presets (5, 27) take rusEFI's uaEFI branch (wasted
spark, primary trigger inverted) on every board; on a Proteus rusEFI keeps one coil and no
inversion.

TunerStudio: Settings, rusEFI engine type. `ce_etype.c` lists, per preset, the rusEFI settings
cefi's tune has no field for (`ce_etype_unmapped`), and, for every rusEFI engine type without
a preset (test and bench types, body-control nodes, types for which rusEFI applies nothing), the
reason (`ce_etype_norow_why`). Some presets give a tune cefi's check refuses (`ce_cfg_check` says why).
The command has then already replaced the tune in RAM with the preset's: it answers out of range and
shows the tune as bad, which cannot be burned (the stored tune stays; pick another preset or fix the
setting). On every board: Ford inline 6 (6 teeth, none missing), GM SBC (8 teeth on the cam) and the
Miata TCU test (10 teeth, a transmission controller with no engine) have no single sync tooth. On a
board whose tune connects no cam input: GY6 (one cylinder) and the VAG 5 cylinder (77) on a crank wheel
need a cam signal. On a board with one cam input: Honda K (it syncs on the exhaust cam, the second
input). The microRusEFI's simultaneous injection refuses Sachs (a two-stroke needs sequential
injection), and the Proteus's fuel pump, fan and main relay outputs refuse the BMW M73 presets (40, 63:
twelve injectors on outputs 1-12; rusEFI's M73 presets move those pins, cefi's presets set no pins).
`BOARD_CHECK` runs every preset on every board and asserts exactly these lists.

The cam inputs follow the preset (`ce_etype_fit_cams`, the last step): cefi's cam input 1 is the board's
cam channel, which is also the second wheel of a two-wheel trigger (`ce_etype_tt_second`: Miata NA,
Ford Aspire, Dodge Ram, Subaru SVX ...), so a preset with such a trigger disconnects it. A two-stroke
disconnects every cam input, an input whose cam has no VVT mode is disconnected (rusEFI ignores its
edges), the MAP cam (Harley) takes input 1's place, input 3 needs input 1, and when the engine sync
cam lost its input this way the others go too. rusEFI keeps the board's `camInputs[]` and skips them;
the tune check would refuse them. A preset that assigns the cylinder count and not the firing order
(the Neon 2003) takes its own 1-3-4-2 where the board's order does not fit (the GM E67's V8).

The Hellen boards' factory tunes carry the settings of rusEFI's `*_boardDefaultConfiguration` that
cefi has fields for: software knock (uaefi, uaefi121, hellen-112-17, hellen-gm-e67, hellen-honda-k,
hellen121nissan, hellen121vag, hellen88bmw, the four Miata boards), fixed rail pressure
compensation (uaefi, hellen-112-17, hellen-honda-k), hellen121nissan's alpha-N, 400 rpm cranking and
fan 85/81, ignition and injection modes, hellen121vag's trigger offset 93 and Bosch quick start cam
(engine type 71, which rusEFI applies nothing for, is that board's own tune). hellen-gm-e67's tune is rusEFI's LS4 V8 (`setGmLs4()`).
hellen-honda-k's tune is rusEFI's `setHondaK()` (12+1 crank wheel, intake and exhaust cams, sync
on the exhaust cam, `PIN_CAM2`) with the board's own calibration on top.
Not carried: the default engine types rusEFI's boards name (121nissan 72, Miata NA96 10) beyond
what the board file sets.

Cam inputs: `PIN_CAM2` .. `PIN_CAM4` are rusEFI's `camInputs[1..3]` (hellen154hyundai 2 inputs,
uaefi and uaefi121 2, hellen-honda-k 2, hellen-alphax-8chan 4). A preset's second cam (`vvtMode[1]`,
`vvtOffsets[1]`) is always set, and its input connected when the board has one.

## STM32F7 boards

| `BOARD=` | rusEFI board | Notes |
|---|---|---|
| `proteus-f7`, `proteus-f7-tcu` | Proteus | the F4 Proteus's outputs; the TCU build is the same wiring under rusEFI's second name |
| `uaefi-pro`, `super-uaefi` | uaEFI PRO, super-uaEFI | |
| `alphax-4chan-f7`, `alphax-8chan-f7` | alphaX 4chan, 8chan | the F4 builds' output numbers; board switches |
| `alphax-gold` | alphaX Gold | outputs 1 - 16 on four TLE9104; board switches |
| `alphax-4k-gdi` | alphaX 4K-GDI | outputs 11 - 24 on four TLE9104; the MC33816 direct injection driver is not supported |
| `hellen154hyundai-f7` | Hellen 154 Hyundai, rev. D and later | injectors and coils through an MC33810 |
| `microrusefi-f7` | microRusEFI | every output but 14 is a TLE8888 channel or needs its enables |
| `subaru-eg33` | Subaru EG33 | pin map only: its driver chips are not supported, so no output works |
| `nucleo-f767` | Nucleo-F767ZI | a development board |

**None has been run on its board.** Each header has the pin table and says where it comes from. A board's `plat`
file (one line, `stm32f7`; a second line `f746` selects the F74x/F75x linker script) chooses the platform.

The smart driver chips (TLE9104, TLE8888, MC33810) are set up over SPI by `chips.c`; until a chip answers, and after a
fault, its outputs are off. The *board switches* (pull-ups, pull-downs, the tachometer's supply) are settings of the tune,
Chips > Board control, as in rusEFI. They apply at once, the engine running or not. On the alphaX 4chan the Digital
Input 2 pull-down shares its pin with output 21, and an output with a job keeps the pin.

These boards have rusEFI's script size (`BOARD_LUA_SIZE` in `board.h`), up to 49000 bytes. The tune's signature carries the
size, so such a board has its own TunerStudio file: `build/fw/<board>/cefi.ini`, not `ini/cefi.ini`.

## Proteus on an STM32H743 (`BOARD=proteus-h7`)

rusEFI's `proteus/board.mk` has an `ARCH_STM32H7` branch (`STATIC_BOARD_ID_PROTEUS_H7`,
`prepend_proteus_h7.txt`; no meta-info env, so rusEFI's CI does not build it). The pin map is
the Proteus F4 one with every function moved to the H743's channel numbers (ADC INPn instead
of the F4's INn; knock 1 on PF4 is ADC3 INP9, knock 2 on PF5 is INP4, as rusEFI's
`knock_config.h` has them for H7). It is the reference board of the H7 platform
(docs/STM32H7.md). The output table is the F4 Proteus's; the factory tune also sets the F4 board's 3.3 V
reference, 2.7k CLT/IAT pull-ups (forced after every load, `BOARD_NTC_PULLUP`) and software knock. `BOARD=proteus-h7
./build.sh blt` builds the bootloader (128 KB, sector 0) and the application behind it at `0x08020000`
(docs/BOOTLOADER.md). **Not run on a chip.**

Wiring kept as data in the header, for the drivers that do not exist yet (`BOARD_WIRING_PINS`):
two TLE9201 H-bridges (ETB 1: PWM PD12, DIR PD10, disable PD11; ETB 2: PD13, PD9, PD8), the
second CAN bus (PB12/PB13), SPI5 (PF7/PF8/PF9), the LPS25 barometer's I2C (PB10/PB11), the
VR conditioners (PE7/PE8), knock 2 (PF5).

## Atlas (`BOARD=atlas`, STM32H743)

rusEFI's `atlas` (disabled in its CI: `meta-info.env-disabled`) defines almost nothing: the
H743 target, WiFi on SPI4 (SCK PE2, MISO PE5, MOSI PE6; ATWINC1500 chip select PE4, reset
PE1, interrupt PE3), no LEDs, no ETB, no software knock. It names no injector, coil, trigger
or sensor pin, so cefi's image **declares no engine I/O: it is safe by default**. There is no
output (`BOARD_OUTS` is one unfitted placeholder, nothing is driven from reset), no trigger or
switch input, and the factory tune assigns nothing; the image gives comms and analog logging
only (the ADC scan reads the Proteus H7 analog pins in analog mode, a high-impedance stand-in
that is not a claim about Atlas's connector). SPI4 and the WiFi pins are kept as data. The real
engine I/O needs the Atlas schematic. No SD card, CAN or knock. **Not run on a chip.**

## uaEFI, H723 build (`BOARD=uaefi-h7`)

rusEFI's `hellen/uaefi/board.mk` has an H7 branch: STM32H723, a 20 MHz crystal that is not
measured, no software knock (the H723's ADC3 is another peripheral). Pins are the Hellen MM100
module's (`hellen_mm100_meta.h`) with uaEFI's connectors and defaults
(`board_configuration.cpp`, `mega-uaefi.cpp`). Built with `-DSTM32H723xx` (the board's `plat`
file has the line `h723`): 768 KB of code below the two tune sectors (0x080C0000), the OTG_HS1
USB core, SRAM1/2 only; docs/STM32H7.md.

| Output | MM100 pin | Default job |
|---|---|---|
| 1–6 | INJ1–6 | injectors 1–6 |
| 7, 8 | INJ7, INJ8 | free low sides |
| 9, 10 | OUT_PWM1, OUT_PWM2 | free; fuel pump (rusEFI default) |
| 11–16 | IGN1–6 | coils 1–6 |
| 17, 18 | IGN7, IGN8 | main relay, fan (rusEFI defaults) |

Inputs: trigger on VR2 (PE1, rusEFI's "safer default"), cams on HALL1 (PE12) and HALL2 (PE13), vehicle speed on
HALL3 (PE14); cefi's choices: flex on PE11, clutch on PE15. Analog: TPS PA4, MAP PC0, CLT PC2,
IAT PC3, battery PA5 (divider 5.853), AFR on the O2S pin PA0, AUX1..3 PB0, PC4, PA7; the sensor
inputs divide by 2.0 (`an_div`). SD card on SPI1 (PB3/PB4/PB5, CS PB6), CAN1 on PD0/PD1, LEDs
(inverted, as the Hellen boards) green PD7, blue PE7, yellow PE8, red PD4. The board power
enable (PE10) is driven high at start-up and the accelerometer chip select (PB7, shared SPI)
is held high from reset.

**The default VR2 trigger needs the VR threshold output (PD14, rusEFI vrThreshold[0]), which is
pending (no VR-threshold library yet): until then PD14 floats and the MAX9924 threshold is
undefined on a real board.** Use a Hall input as the trigger or drive PD14 externally. The factory
tune sets CLT / IAT to rusEFI's common NTC (18k at -20 C, 2.1k at 23.9 C, 100 at 120 C) behind
the 4.7k pull-up (`HELLEN_TUNE`, the F4 and F7 Hellen boards' front end: the 3.3 V reference and the sensor
layer's bias resistors as well; the pull-up forced after every load), TPS to 0.5-3.25 V and rusEFI's fixed
rail pressure compensation (300 kPa).

Wiring kept as data: two TLE9201 H-bridges (ETB 1: PWM PC7, DIR PC8, disable PB14; ETB 2: PC9,
PB15, PA10), the MAX31855 EGT chip on SPI3 (SCK PC10, MISO PC11, CS PA15), CAN2 (PB12/PB13),
CAN3 (PD12/PD13, shared with INJ8 and OUT_PWM1), the VR threshold output (PD14),
the LPS25 I2C (PB10/PB11), USART2 (TX PD5, RX PD6 by silicon function; rusEFI's setHellenUart2 has them swapped), the 5 V diagnostic input (PC12), the knock input
(PA2, ADC2: not usable by cefi's ADC3 knock). **Not run on a chip.**

## Hellen81 (`BOARD=hellen81`, STM32H743)

rusEFI's `hellen/hellen81` (disabled in its CI: `meta-info.disabled_env` names `PROJECT_CPU=ARCH_STM32H7`, as Atlas
is disabled) on the original Hellen MCU module, plain H743 (no linker override, crystal measured). Pins from
`board_configuration.cpp`, `connectors/main.yaml`, `hellen_meta.h`, `hellen_original_mcu_meta.h`.

| Output | Pin | Default job |
|---|---|---|
| 1-8 | INJ1-8 (G7 G8 D11 D10 D9 F12 F13 F14) | injectors 1-4 |
| 9-16 | IGN1-8 (I8 E5 E4 E3 E2 B8 B9 E6) | coils 1-4 |
| 17-20 | G2, D12, I2, D14 | fuel pump, fan, main relay, tach (rusEFI defaults) |
| 21-30 | H15 G4 D15 G3 A9 H14 I1 I0 D13 H13 | free (A/C relay, CEL, fuel consumption, purge, O2 heaters, canister heater, starter, reserved) |

Inputs: trigger B1, cam A6, VSS F11; cefi's choices: A/C switch C4, clutch A7. Analog: TPS PA4, MAP PC0,
CLT PC2, IAT PC3, battery PA5 (divider 5.853), AFR PA0, AUX1..3 on MAP2 PC1, MAP3 PA2, PPS PA3; sensors
divide by 2.0 and CLT/IAT use the 4.7k pull-up NTC table (`HELLEN_TUNE`, as uaEFI H7). SD on SPI2 (PB13/PB14/PB15, CS PB12), CAN1 PD0/PD1,
LEDs (inverted) comms H10, warning H11, error H8, no running LED. Wiring as data: the idle-stepper H-bridge pins C6 C7 C8 C9
(`useHbridgesToDriveIdleStepper`). **Not run on a chip.**

## f407-discovery (`BOARD=f407-discovery`)

STM32F4DISCOVERY wired as a Frankenso (rusEFI's first target). Pin map exactly as rusEFI's
`f407-discovery` board and the Frankenso defaults it inherits (`setFrankensoConfiguration`):

| Output | Pin | Default job |
|---|---|---|
| 1–4 | PB9, PE2, PB8, PB7 | injectors 1–4 |
| 5–8 | PE14, PC7, PC9, PE10 | coils 1–4 |
| 9 | PC13 | idle valve |
| 10, 11, 12 | PE4, PD7, PE5 | fuel pump, main relay, fan |

Trigger PC6 (no cam input), knock PA3 (ADC3), CAN2 on PB12 (RX) / PB6 (TX), the blue LED
PD15 as the comms LED. ADC, rusEFI's `DEFAULT_FRANKENSO` configuration throughout: battery
PC4, TPS PA2, MAP PA0, CLT PC2, IAT PC1, AFR PC3; aux inputs PA1, PA4, PC5 (cefi's choice).
The board's own `f407_discovery_DefaultConfiguration` (MAP IN4, CLT IN6, IAT IN7, AFR IN14)
is overwritten by `applyEngineType` in rusEFI, so it is not used. Caveat: `board.mk` passes
`$(DEFAULT_ENGINE_TYPE)` to `DDEFS`, not `$(VAR_DEF_ENGINE_TYPE)`, so a plain rusEFI build
may come up as `MINIMAL_PINS` (no injector or ignition pins); we follow the Frankenso intent.
rusEFI's CLT/IAT bias resistor of 2700 has no tune field in cefi. Battery divider 8.6.
**Not yet run on a board.**

## f429-discovery and nucleo_f429 (dev boards)

rusEFI sets no engine pins on either (default engine `MINIMAL_PINS`); `board.h` keeps what it
does fix, and says where cefi chose.
- `f429-discovery` (STM32F429I-Discovery): running LED PG13, error LED PG14, USB on the
  OTG_HS core in full speed mode on PB14/PB15 (`BOARD_USB_HS`). Twelve outputs and the
  trigger inputs on pins the board file leaves unnamed. Only PA5 and PC3 reach ADC1 free of
  other uses, so the sensor inputs share those two.
- `nucleo_f429` (NUCLEO-F429ZI): LEDs PB0 (running), PB7 (comms), PB14 (error); the clock is
  the ST-LINK's 8 MHz (`BOARD_HSE_BYPASS`); the Ethernet pins rusEFI reserves are kept
  clear. Twelve outputs on Arduino/ZIO header pins, crank PG2, cam PG3, CAN1 PD0/PD1.

Both build with the 1 MB-flash image (tune in sector 11); the F429's second megabyte is
unused. **Not yet run on a board.**

## at_start_f435 and m74_9 (Artery AT32F435)

These two use the AT32F435 platform, `src/plat/at32f435`: see [AT32F435.md](AT32F435.md)
for the chip, what differs from the STM32F4 and how little of it was checked. A board's
`plat` file (`src/boards/<name>/plat`, one line) names the platform; no file means
`stm32f4`. Their firmware takes the same shared main loop (`src/plat/stm32common/main.c`) as the F4, F7
and H7 boards.
- `at_start_f435`: Artery's evaluation board, rusEFI's `at_start_f435` (LEDs, USB, 8 MHz
  crystal; the engine pins are cefi's choice).
- `m74_9`: Itelma M74.9, an AT32F435 with an L9779 engine driver; the outputs are the L9779's
  direct input pins and only switch once the L9779 is enabled over SPI (its driver is in the core,
  `ce_l9779`, but no platform runs it yet). No USB, so no tuner link yet.

## Adding a board

1. Copy a header to `src/boards/<name>/board.h` and fill it in from the board's own
   source: schematic, pin map, or its rusEFI `board_configuration.cpp` and connector
   `.yaml` files. Say where each fact came from.
2. Add `tests/test_board_<name>.c`, like the existing ones, and register it in
   `tests/main.c` and `tests/t.h`. It checks the board's factory tune and that no pin is
   listed twice. An H7 board also lists the wiring of chips cefi has no driver for as
   `BOARD_WIRING_PINS`, and the test (`tests/board_check_wiring.h`) checks those pins clash
   with nothing, that each EXTI line is taken once, and that SD, CAN, SPI and I2C pins are pins
   that carry that signal.
3. Run `./build.sh test` and `./build.sh boards`.

Boards on other MCU families need their own `src/plat/` directory and a `plat` file in the board
directory (see `src/boards/proteus-f7/plat`; the H743 is `src/plat/stm32h7`, a second line `h723` there
selects the STM32H723, see `src/boards/uaefi-h7/plat`; the AT32F435 boards' is `at32f435`, see AT32F435.md). See
docs/ROADMAP.md.

# Boards

A board is one header, `src/boards/<name>/board.h`. Build it with
`BOARD=<name> ./build.sh fw`. The output goes to `build/fw/<name>/`. All boards share the
STM32F4 platform code in `src/plat/stm32f4/`, except boards with a `plat` file naming
another platform (`proteus-h7`, `atlas`, `uaefi-h7`, `hellen81`: `src/plat/stm32h7/`, docs/STM32H7.md). `board_cfg.h` lists what a header must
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

## Proteus on an STM32H743 (`BOARD=proteus-h7`)

rusEFI's `proteus/board.mk` has an `ARCH_STM32H7` branch (`STATIC_BOARD_ID_PROTEUS_H7`,
`prepend_proteus_h7.txt`; no meta-info env, so rusEFI's CI does not build it). The pin map is
the Proteus F4 one with every function moved to the H743's channel numbers (ADC INPn instead
of the F4's INn; knock 1 on PF4 is ADC3 INP9, knock 2 on PF5 is INP4, as rusEFI's
`knock_config.h` has them for H7). It is the reference board of the H7 platform
(docs/STM32H7.md). The output table is the F4 Proteus's. **Not run on a chip.**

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
the 4.7k pull-up (a 16-point table in `board.h`) and TPS to 0.5-3.25 V.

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
divide by 2.0 and CLT/IAT use the 4.7k pull-up NTC table. SD on SPI2 (PB13/PB14/PB15, CS PB12), CAN1 PD0/PD1,
LEDs (inverted) comms H10, warning H11, error H8, no running LED. Wiring as data: the idle-stepper H-bridge pins C6 C7 C8 C9
(`useHbridgesToDriveIdleStepper`). **Not run on a chip.**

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

Boards on other MCU families (STM32F7) need their own `src/plat/` directory and a `plat` file
in the board directory (see `src/boards/proteus-h7/plat`; the H743 is `src/plat/stm32h7`, a
second line `h723` there selects the STM32H723, see `src/boards/uaefi-h7/plat`). See
docs/ROADMAP.md.

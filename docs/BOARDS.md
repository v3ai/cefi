# Boards

A board is one header, `src/boards/<name>/board.h`. Build it with
`BOARD=<name> ./build.sh fw`. The output goes to `build/fw/<name>/`. All boards share the
STM32F4 platform code in `src/plat/stm32f4/`, except boards with a `plat` file naming
another platform (`proteus-h7`: `src/plat/stm32h7/`, docs/STM32H7.md). `board_cfg.h` lists what a header must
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

## Proteus pinout on an STM32H743 (`BOARD=proteus-h7`)

rusEFI has no Proteus H7 (its H7 boards are the uaEFI H723 build and Atlas), so this is not
hardware that exists: the Proteus F4 pin map with every function moved to the H743's
channel numbers (ADC INPn instead of the F4's INn; knock on PF4 is ADC3 INP9). It is the
reference board of the H7 platform (docs/STM32H7.md) and what a real Proteus H7 would
need. The output table is the F4 Proteus's. **Not run on a chip.**

## Adding a board

1. Copy a header to `src/boards/<name>/board.h` and fill it in from the board's own
   source: schematic, pin map, or its rusEFI `board_configuration.cpp` and connector
   `.yaml` files. Say where each fact came from.
2. Add `tests/test_board_<name>.c`, like the existing two, and register it in
   `tests/main.c` and `tests/t.h`. It checks the board's factory tune and that no pin is
   listed twice.
3. Run `./build.sh test` and `./build.sh boards`.

Boards on other MCU families (STM32F7) need their own `src/plat/` directory and a `plat` file
in the board directory (see `src/boards/proteus-h7/plat`; the H743 is `src/plat/stm32h7`). See
docs/ROADMAP.md.

# Boards

A board is one header, `src/boards/<name>/board.h`. Build it with
`BOARD=<name> ./build.sh fw`. The output goes to `build/fw/<name>/`. The STM32F4 boards share the
platform code in `src/plat/stm32f4/`; a board with a `plat` file uses that platform instead. `board_cfg.h` lists what a header must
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
`stm32f4`.
- `at_start_f435`: Artery's evaluation board, rusEFI's `at_start_f435` (LEDs, USB, 8 MHz
  crystal; the engine pins are cefi's choice).
- `m74_9`: Itelma M74.9, an AT32F435 with an L9779 engine driver; the outputs are the L9779's
  direct input pins and only switch once the L9779 is enabled over SPI (its driver is in the core,
  `ce_l9779`, but no platform runs it yet). No USB, so no tuner link yet.

## Adding a board

1. Copy a header to `src/boards/<name>/board.h` and fill it in from the board's own
   source: schematic, pin map, or its rusEFI `board_configuration.cpp` and connector
   `.yaml` files. Say where each fact came from.
2. Add `tests/test_board_<name>.c`, like the existing two, and register it in
   `tests/main.c` and `tests/t.h`. It checks the board's factory tune and that no pin is
   listed twice.
3. Run `./build.sh test` and `./build.sh boards`.

Boards on another MCU family need their own `src/plat/<name>/` directory and a one-line
`src/boards/<board>/plat` file naming it (as the AT32F435 boards have; see AT32F435.md).
See also docs/ROADMAP.md.

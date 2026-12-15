# Boards

A board is one header, `src/boards/<name>/board.h`. Build it with
`BOARD=<name> ./build.sh fw`. The output goes to `build/fw/<name>/`. The main program in
`src/plat/stm32common/` is the same for every board. The chip code is the STM32F4's in
`src/plat/stm32f4/`, unless the board has a `plat` file: one line names the platform directory, and an
optional second line the chip variant (`f746`). `proteus-f7` builds that way on the STM32F767 platform in
`src/plat/stm32f7/`. Each platform's `board_cfg.h` lists what a header must define and what it may leave
out.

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

## Adding a board

1. Copy a header to `src/boards/<name>/board.h` and fill it in from the board's own
   source: schematic, pin map, or its rusEFI `board_configuration.cpp` and connector
   `.yaml` files. Say where each fact came from.
2. Add `tests/test_board_<name>.c`, like the existing two, and register it in
   `tests/main.c` and `tests/t.h`. It checks the board's factory tune and that no pin is
   listed twice.
3. Run `./build.sh test` and `./build.sh boards`.

Boards on other MCU families (STM32H7) need their own `src/plat/` directory. See
docs/ROADMAP.md.

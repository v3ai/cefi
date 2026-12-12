# Bench: the trigger stimulator

`stim` is a second firmware target. It turns an STM32F407 Discovery board into a crank and
cam signal generator: it plays a trigger pattern out of two GPIO pins, so an ECU (cefi,
or rusEFI for comparison) can be run on the bench with no engine. The rpm and the pattern
are set over USB serial.

```sh
./build.sh stim        # build/fw/stim/stim.elf, .bin, .hex  (arm-none-eabi-gcc)
./build.sh stimboot    # boot the image on QEMU's STM32F405 machine, see below
```

Flash `build/fw/stim/stim.bin` at 0x08000000 (ST-LINK on the Discovery's own debug
connector, or DFU with BOOT0 high; the same ways as the engine firmware). Plug a USB cable
into the **USB OTG FS** connector (CN5 on the Discovery, not the ST-LINK one). The board shows up as a serial port (USB product string "cefi trigger
stimulator"; `/dev/ttyACM0` on Linux).

## Patterns come from the tests

The pattern geometry is not written twice. `src/core/ce_stim.c` builds the Miata NA, Miata
NB and missing-tooth wheel patterns, and both the stim firmware and the engine tests'
simulator (`tests/test_engine.c`) use it. The edge angles in a bench run are the angles the
simulator feeds the engine, so a difference between the bench and the simulator comes from
the ECU, the wiring or the signal levels, not from two copies of a table. Host tests
(`tests/test_stim.c`) check edge counts and angles of every pattern and the player's edge
times (to one timer tick, with no drift).

A pattern is a list of edges over the 720-degree cycle. Angles are measured from top dead
centre of cylinder 1; the player starts at the first edge of the list.

| `p` argument | what it plays |
|---|---|
| `na` | Miata NA cam/crank sensor (CAS): SGT (crank channel) and SGC (cam channel) |
| `nb` | Miata NB: 4-tooth-per-turn crank (as 8 teeth per cycle) and the 3-pulse cam, cam sync at 90 degrees |
| `N-M` | missing-tooth wheel of N teeth with M missing, on the crank, two turns per cycle, no cam signal |
| `N-M cam [off]` | the same plus one cam tooth rising at `cam` degrees (0..719.99); `off` = angle of tooth 0 in degrees (default 0) |
| `N-Mc [off]` | the wheel on the cam (one 720-degree turn per cycle), crank channel only |

N is 3..200 and M is 1..N-2; the edges of both turns must fit 260 (so N-M is at most 65 on
the crank, 64 with a cam tooth). Cam teeth and the cam phase are 20 degrees high. Examples: `p 36-1`,
`p 60-2 100`, `p 36-1 100 -80`, `p 24-1c`.

## Protocol

Text, one command per line (CR, LF or CR LF), at any serial speed (it is a USB virtual
port; the setting is ignored). Each command gets one reply line: `ok`, or `err <what>`. Commands that
change the pattern or the phase while playing take effect at the next cycle start (every
720 degrees), so the signal never has a half-cycle splice; the rpm changes at the next edge.

| command | meaning |
|---|---|
| `p <pattern>` | choose the pattern (table above) |
| `r <rpm>` | rpm, 10 to 20000, one decimal allowed (`r 850.5`); cancels a ramp |
| `n <deg>` | cam phase offset in degrees, -360 to 360, decimals allowed (`n -12.5`). Shifts the cam channel against the crank (a VVT shift, or a cam belt one tooth out); crank-only patterns ignore it |
| `g` | go. Starts the pattern from its first edge 10 ms later. Both pins first go to the level the pattern leaves after its last edge |
| `s` | stop. The pins hold their level |
| `a <from> <to> <seconds>` | start an rpm ramp, linear in time, 1 to 3600 s, then hold `<to>`. Set when it is sent; it runs while playing |
| `?` | status: `p 36-1 r 600 n 0 stop` (pattern, rpm, phase, `run` or `stop`) |

A session, to run a 36-1 crank with a cam tooth from 800 rpm up to 3000 over 20 s:

```sh
stty -F /dev/ttyACM0 115200 raw -echo
exec 3<>/dev/ttyACM0
printf 'p 36-1 100\nn 0\na 800 3000 20\ng\n' >&3
timeout 1 cat <&3          # ok ok ok ok
printf 's\n' >&3
```

The defaults at reset are `36-1`, 600 rpm, phase 0, stopped. Nothing plays until `g`.
If the crystal is not found at start-up, the red LED (PD14) comes on and the board does
not answer (USB needs the crystal's accurate 48 MHz).

## Timing

TIM2 counts at 84 MHz. The next edge's time is computed as an exact fraction of the
cycle, with the remainder carried to the next edge, so every edge is within one tick
(12 ns) of `angle * cycle_time / 720` with no drift over any run length (`tests/test_stim.c`
checks this over thousands of cycles, including a wrapping timer). The edge is written to
its pin from the TIM2 compare interrupt, the only interrupt that is enabled, at the highest
priority, as the first thing the handler does. The remaining jitter is the interrupt
latency's variation (a few cycles at 168 MHz, tens of nanoseconds). Parsing a command line
masks the interrupt for some microseconds, so one edge can be late by that much if you type
while playing; send commands in the gaps if you are measuring jitter. A command that builds
a pattern (`p`, `n`, `g`) takes longer with the interrupt masked, and a pattern change
while playing is built inside the interrupt at the cycle's end; at high rpm on a wheel with
many teeth that can make the next few edges late (they then come back to back). Change
patterns while stopped, or ignore the first cycle after a change. The timer is exact
to the 8 MHz crystal, which is measured against the HSI at start-up as in the engine
firmware (`clock.c`).

The rpm range is 10 to 20000, so a gap between edges is under 2^31 ticks.

## Wiring

All signals are 3.3 V logic, push-pull, from the Discovery's headers:

| stim pin | signal |
|---|---|
| PE7 | crank |
| PE8 | cam |
| GND | common ground with the ECU: required |
| PD12 (green LED) | on while playing |
| PD14 (red LED) | no crystal |

Connect PE7 to the ECU's crank input, PE8 to its cam input, and a GND pin of the Discovery
to the ECU's signal ground. The ECU must be powered (the ECU's own supply and the USB
supply of the Discovery are separate; only ground is shared). Notes:

- **Hall (digital) inputs** (the miata-ecus board's HALL1/HALL2, the NB cam sensor, the
  NA CAS): these take a logic signal. 3.3 V is enough for 3.3 V inputs. Boards that
  expect a 5 V Hall signal or have a pull-up to 5 V may need a level shifter or a
  pull-up to 5 V with an open-drain stage; check the board's schematic. Never connect
  the stim pins to anything that can drive them above 3.3 V.
- **VR (variable reluctance) inputs** (the NB crank sensor, and the sensors on most 36-1
  wheels, are VR): a VR conditioner (MAX9926, LM1815, a discrete comparator) expects an AC
  signal that crosses zero as a tooth passes, not a 0 to 3.3 V square wave. A square
  wave through a capacitor and a resistor divider (a high-pass filter, about 1 V
  peak at the input) can fake it; a small audio transformer gives a closer waveform.
  Matching the ECU's threshold and hysteresis is the ECU's job: start at 2 V peak and
  look at the conditioner's digital output. This is the part of the bench not tried
  here; the stim only makes the digital pattern.
- The NA CAS and NB wheels as produced here are the signals as the *conditioned* digital
  inputs of the engine tests see them. Edge polarity is the same as in the simulator.

## Capturing the ECU's outputs and comparing

Connect a logic analyzer (a cheap 8-channel Saleae-compatible one works with sigrok's
fx2lafw driver) to: the crank pin, the cam pin, and the ECU's injector and coil driver
outputs (at the logic side, 3.3 V or 5 V as the board has them; never at the coil
or injector itself without an attenuator). Share ground.

```sh
sigrok-cli --scan
sigrok-cli -d fx2lafw --config samplerate=4m --time 3s \
    --channels D0=crank,D1=cam,D2=inj1,D3=ign1 \
    -O vcd -o capture.vcd
```

Start the stim (`g`) first, set the rpm, let the ECU sync, then run the capture. Edge
times in the capture, in microseconds from the first crank edge of a cycle, give the
engine angle of every output edge at constant rpm:

    angle (deg) = (t - t0) * rpm * 6 / 1e6      (mod 720)

where `t0` is the time of a crank edge whose pattern angle is known (`ce_stim_pat_*`: for
36-1, tooth 0 rising is angle `off`, which is 0 by default). In the simulator, the same
quantity is what `tests/test_engine.c` logs for each output action (`angle_at`) and checks
against the tune: injector open and close angles, coil dwell start and spark angles, per
cylinder. So the comparison to make is: for the same tune, rpm and pattern, the angle of
each injector/coil edge from the capture equals the one the test prints, up to the ECU's
own timing resolution (the engine core schedules in microseconds, so at 6000 rpm one
microsecond is 0.036 degree). A difference in a single cylinder points at the pin mapping
or the driver; a growing difference with rpm at the dwell or latency compensation.
`r`, `a` and `n` let you sweep this: step the rpm, or ramp it, and shift the cam phase to
see the VVT angle and the cam-dependent outputs follow.

I have not run `sigrok-cli` against a real analyzer in writing this: the options above are
from its manual and may need small changes for your device.

## What QEMU can and cannot show

`./build.sh stimboot` runs the image on QEMU's `netduinoplus2` machine (an STM32F405) and
reads it through QEMU's monitor. It shows that the image links, starts, gets through the
clock set-up and initialises the player (the 36-1 default, 600 rpm in memory) and that the
CPU is in `main` rather than a fault handler.

It cannot show anything about the signals. QEMU's STM32F405 forces the "no crystal" path
(as for the engine firmware), so USB is never started and no command can be sent. It does
not model GPIO, so nothing appears on PE7/PE8, and it does not model the timer's compare
interrupt, so the edge handler never runs. The timing and the protocol are therefore
tested on the host (`./build.sh test`), where the player is run against a simulated clock;
the same code is built into the firmware. What no test has covered is the register-level
set-up of TIM2 and the pins and the USB link on a real board.

## Bench checks for the tune pages (step 4d)

The host tests and the QEMU run cannot say what TunerStudio does with the `.ini`; these are done once on
the bench, with a board and TunerStudio (the ECU, not the stimulator):

1. **A5: an old `.msq` loads by name.** Save an `.msq` from a firmware before 4d (three pages), connect
   to the 4d firmware with the new `.ini` (four pages: settings 1 at 0x0000, the second tables at
   0x0300, the Lua script at 0x0400, settings 2 at 0x0500), and open that `.msq`. Every settings-1,
   settings-2 and Lua value must be restored: TunerStudio has to match constants by name, not by page
   ordinal or identifier. If it does not, keep the firmware identifiers and have mkini list settings 2
   as `.ini` page 2 (an `.ini`-only change, `@PAGE:` order in `tools/cefi.ini.in`), and run old
   `.msq` files through `msq2cefi`.
2. **Signature.** TunerStudio asks for a new project on connect (`p4096+1268+8192+26624`): the old
   `.ini` must be refused, not silently used.
3. **Every page round trip.** Connect, let TunerStudio read all four pages (about 40 KB: 0.85 s at 115200
   baud, less on USB), then burn each page once; reconnect and confirm the CRC check (`k`) of each page
   passes without a resync. The second tables and the settings-2 burn are separate records (`CEF4`,
   `CEF2`).
4. **Upgrade from a stored rusefi-port or main tune.** Flash 4d over a board that holds one: it must
   start with the stored page 1, the factory settings 2 (a rusefi-port settings 2 loses its sensor
   fields to defaults, as designed) and second tables copied from page 1.

## Porting to another board

Change `src/plat/stim/board.h`: the crystal (`BOARD_HSE_HZ`), the two output pins and the
LED pins. Any STM32F405/407/415/417 board with USB on PA11/PA12 works. A Nucleo board's
USB link is usually the ST-LINK's virtual COM port on a USART instead; that needs a UART
driver in `src/plat/stim`, which does not exist yet (the protocol is the same).

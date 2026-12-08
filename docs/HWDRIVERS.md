# Hardware sensor and peripheral drivers

Host-testable libraries in `src/core` for the chips rusEFI's `hw_layer/drivers` and
`hw_layer/sensors` support. Each takes its settings from a small C config struct (with
rusEFI's defaults in a `*_defaults()` function) and talks to the hardware through the
callback tables of `ce_hwio.h` (I2C, SPI, byte streams), so the same code runs against
emulated chips in `tests/` and on any platform that can supply the transfers. None of them
is wired into the engine loop or the tune yet: the tune page is full, so the settings are
listed below for the second tune page, and the platform layer (`src/plat`) still has to
provide the buses and call the poll functions.

| Library | Chips / feature | rusEFI source | Poll |
|---|---|---|---|
| `ce_sent` | SENT (SAE J2716) decoder, CRC4/CRC6, fast and slow channels, GM/Ford TPS, GM fuel pressure | `libfirmware/sent`, `hw_layer/drivers/sent`, `tps.cpp`, `init_fluid_pressure.cpp` | `ce_sent_decode` per falling edge |
| `ce_xadc` | ADS1015, ADS7128 (ADC and GPIO), MCP3208 | `hw_layer/drivers/adc` | ADS7128 every 100 ms |
| `ce_dac` | on-chip DAC, MCP4728 (5 chips, 20 outputs, address programming) | `drivers/dac.cpp`, `mcp4728.cpp` | on demand |
| `ce_sflash` | W25Q and SST26F SPI NOR flash: read, page program, erase | `drivers/flash` | on demand |
| `ce_hip` | HIP9011 / TPIC8101 knock chip: gain, band and integrator tables, SPI protocol, advanced mode | `sensors/hip9011.cpp`, `hip9011_logic.cpp` | per ignition event, worker pass |
| `ce_egt` | MAX31855, MAX31856, MAX6675 | `sensors/max3185x.cpp` | every 100 ms (250 ms with a MAX6675) |
| `ce_lps` | LPS22HB, LPS22HH, LPS25HB barometer | `sensors/lps25.cpp` | every 250 ms |
| `ce_gps` | NMEA GPGGA / GPRMC parser and the UART line assembler | `algo/nmea.cpp`, `sensors/gps_uart.cpp` | per received byte |
| `ce_accel` | LIS302DL, LIS3DSH SPI accelerometers | `sensors/accelerometer.cpp`, ChibiOS-Contrib `lis302dl.c`, `lis3dsh.c` | periodic |
| `ce_kline` | Honda K-line frames, CRC-8, A/C request, coolant gauge answer | `hw_layer/kline.cpp`, `crc8hondak.cpp` | loop |

## Tests

`tests/test_sent.c` runs rusEFI's nine SENT logic analyser captures (first 1500 pulses
each, `tests/sent_data.c`) and checks every decoder number against what rusEFI's own
`sent_decoder.cpp` gives for the same pulses. `tests/test_drv_a.c` and `tests/test_drv_b.c`
translate rusEFI's `test_dac.cpp`, `test_mcp4728.cpp`, `test_lps25.cpp`,
`testGpsParser` and `test_kline_bytes_aggregator.cpp`, and check the exact SPI/I2C frames
of the other drivers against emulated chips; the HIP9011 tables and index lookups, the
NMEA results and the K-line CRCs are compared with rusEFI's code run on the same inputs.

## Not translated

The ChibiOS-Contrib LIS2DW12 and LSM303AGR (LIS2DH12) accelerometer drivers, the
quad-SPI (WSPI) modes of the flash drivers, memory-mapped flash access, and the ICU
hardware layer of SENT (`sent_hw_icu.cpp`, a platform job). The Bosch YRS 3 yaw rate
sensor file of rusEFI contains an empty init function only.

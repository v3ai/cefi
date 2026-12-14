# Hardware sensor and peripheral drivers

Host-testable libraries in `src/core` for the chips rusEFI's `hw_layer/drivers` and
`hw_layer/sensors` support. They talk to the hardware through two interfaces, the same for
every driver: an I2C bus is a `ce_i2c_bus` (`ce_i2c.h`, with the bit-banged bus), a chip on
a SPI bus is a `ce_spi_ops` (`ce_spi.h`: the platform drives the chip select; `block` is an
optional call for a whole transaction). `ce_hwio.h` has the byte streams (UART) and the quad
SPI bus of the flash. So the same code runs against emulated chips in `tests/` and on any
platform that can supply the transfers.

`ce_extdev` runs the drivers that rusEFI configures from the tune: the I2C buses, the PCA9685,
MC33972 and DRV8860, the accelerometer, the MAX3185x, the LPS2x, the SENT input, the K-line, the
DAC, the idle stepper and the ignition key input. It reads the tune, feeds the sensor
registry, the engine, the Lua hooks and the output channels, and needs one table of calls
from the platform (`ce_xd_io`). No platform fills it in yet: the boards cefi has are without
these chips. The others are libraries only (rusEFI has no tune fields for them, or the board
code configures them): HIP9011, the external ADCs, the MCP4728, the serial flash, GPS.

| Library | Chips / feature | rusEFI source | Poll |
|---|---|---|---|
| `ce_sent` | SENT (SAE J2716) decoder, CRC4/CRC6, fast and slow channels, GM/Ford TPS, GM fuel pressure | `libfirmware/sent`, `hw_layer/drivers/sent`, `tps.cpp`, `init_fluid_pressure.cpp` | `ce_sent_decode` per falling edge |
| `ce_xadc` | ADS1015, ADS7128 (ADC and GPIO), MCP3208 | `hw_layer/drivers/adc` | ADS7128 every 100 ms |
| `ce_dac` | on-chip DAC, MCP4728 (5 chips, 20 outputs, address programming) | `drivers/dac.cpp`, `mcp4728.cpp` | on demand |
| `ce_sflash` | W25Q and SST26F SPI NOR flash over SPI or quad SPI (WSPI: QPI, 4 line reset, dummy cycles): read, page program, erase | `drivers/flash` | on demand |
| `ce_hip` | HIP9011 / TPIC8101 knock chip: gain, band and integrator tables, SPI protocol, advanced mode | `sensors/hip9011.cpp`, `hip9011_logic.cpp` | per ignition event, worker pass |
| `ce_egt` | MAX31855, MAX31856, MAX6675 | `sensors/max3185x.cpp` | every 100 ms (250 ms with a MAX6675) |
| `ce_lps` | LPS22HB, LPS22HH, LPS25HB barometer | `sensors/lps25.cpp` | every 250 ms |
| `ce_gps` | NMEA GPGGA / GPRMC parser and the UART line assembler | `algo/nmea.cpp`, `sensors/gps_uart.cpp` | per received byte |
| `ce_accelerometer` | LIS2DW12 (SPI), LIS2DH12 / LSM303AGR (SPI, or I2C with its compass), LIS302DL, LIS3DSH (SPI): bias, sensitivity and full scale setters, stop | `sensors/accelerometer.cpp`, ChibiOS-Contrib `lis2dw12.c`, `lsm303agr.c`, `lis302dl.c`, `lis3dsh.c` | every 20 ms |
| `ce_extdev` | the tune to these drivers, one object | `smart_gpio.cpp`, `init_egt.cpp`, `init_baro.cpp`, `idle_hardware.cpp` ... | 1 kHz loop |
| `ce_kline` | Honda K-line frames, CRC-8 (`ce_crc8`), A/C request, coolant gauge answer | `hw_layer/kline.cpp`, `crc8hondak.cpp` | loop |

## Tests

`tests/test_sent.c` runs rusEFI's nine SENT logic analyser captures (first 1500 pulses
each, `tests/sent_data.c`) and checks every decoder number against what rusEFI's own
`sent_decoder.cpp` gives for the same pulses. `tests/test_drv_a.c` and `tests/test_drv_b.c`
translate rusEFI's `test_dac.cpp`, `test_mcp4728.cpp`, `test_lps25.cpp`,
`testGpsParser` and `test_kline_bytes_aggregator.cpp`, and check the exact SPI/I2C frames
of the other drivers against emulated chips; the HIP9011 tables and index lookups, the
NMEA results and the K-line CRCs are compared with rusEFI's code run on the same inputs.
`tests/test_accel2.c` checks the accelerometer I2C, compass, setter and stop frames and
numbers (rusEFI has no tests for them; they were confirmed against its drivers compiled
on the host). `tests/test_sflash_wspi.c` checks every command of the quad-SPI flash paths
(opcode, line counts, address, dummy cycles, alternate bytes) against an emulated chip.

## Not translated

Memory-mapped flash access (`snor_memmap_read`, `WSPI_SUPPORTS_MEMMAP`: it configures the
MCU's QUADSPI peripheral) and the ICU hardware layer of SENT (`sent_hw_icu.cpp`), both
platform jobs. The quad-SPI command sequences of the flash drivers are translated: the
platform provides a `ce_wspi` callback (command, address, alternate and data phases with
their line counts, dummy cycles) and calls `ce_sflash_init_wspi`. The Bosch YRS 3 yaw rate
sensor file of rusEFI contains an empty init function only.

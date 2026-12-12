# WiFi (ATWINC1500)

rusEFI's WiFi console (`console/wifi_console.cpp`, `hw_layer/atwinc1500/wifi_bsp.cpp`) and its
firmware updater (`console/wifi_firmware_updater.cpp`) sit on Microchip's ASF driver
(`ext/atwinc1500`). That driver is under Microchip's own licence, which is not compatible with
GPL v3, so cefi does not use or read it. `src/core/ce_winc.c` is a clean-room driver written
from Microchip's public *ATWINC15x0 Wi-Fi Network Controller Software Design Guide* (online
edition, onlinedocs.microchip.com): chapter 13 (HIF protocol, "Frame Transmit"), chapter 14
(WINC SPI protocol: Command Format, Response Format, Data Packet Format, Error Recovery,
Clockless Registers Access, SPI Level Protocol Example 14.3.1 TX and 14.3.2 RX).

## What is implemented and tested (tests/test_winc.c, simulated module)
- SPI client protocol: commands C3, C4 (clockless registers), C7, C8 (DMA extended write and
  read, packetised with the 1111/order nibbles), C9, CA (single word), CF (soft reset);
  optional CRC7 on commands and CRC16 on data; response and error-state handling.
- HIF transport: wake, sleep, send (NMI_STATE_REG header, RCV_CTRL_2 request, DMA address
  register 0x150400, header + control + data blocks, RCV_CTRL_3 done) and receive
  (RCV_CTRL_0/1, header and payload, RX done). The tests follow the steps of the documentation's
  examples 14.3.1/14.3.2, with the differences listed in item 8 below (test `t_hif_send`,
  `t_hif_recv`; the expected strings are the driver's own output, checked by hand).
- The socket service rusEFI's wifi_console has (AP, bind, listen, accept, recv queue, one send
  at a time) as a polled state machine, and TunerStudio over it (`ce_winc_ts_service`).
- rusEFI's firmware-updater serial protocol (`ce_winc_upd`), with a flash callback interface.
- STM32F4 SPI/pin glue (`src/plat/stm32f4/winc.c`, `./build.sh wificheck`).

## What the public pages do not give (so it is NOT implemented, no guessing)
1. **HIF group and opcode numbers and message layouts** for: the access point request
   (`m2m_wifi_enable_ap`, its AP configuration structure), socket bind, listen, accept, recv,
   send, close and their events, the firmware version request/response. The guide's HIF header
   page names the enums (`tenuM2mReqGroup`, `tenuM2mApCmd`, ...) and points to `m2m_types.h`;
   only group 1 / opcode 0x30 (a scan request) appears, in the 14.3.1 example. These sit
   behind `ce_winc_profile` (build/parse callbacks; `build` returns 2 for a request that has no
   message, as accept, which Microchip's API documents as a no-op); a board can fill it from the manual's
   per-API pages if those turn out to carry the layouts, or from a documented source.
2. **Chip start-up**: the register sequence that boots the firmware and detects that it is
   running (chip id, firmware-ready flag), the firmware version register and the
   driver/firmware compatibility rule, the bus setup the driver does after reset (rusEFI's
   `nm_bus_init` only toggles reset for 10 ms + 10 ms; the rest is in the driver). The service
   waits `boot_ms` after reset and calls the profile's optional `check`.
3. **Byte order of 32-bit read data** on the wire. The documentation shows values
   ("`CA 00 F3` then value 0x00037AA0"), not the byte sequence. `rd_lsb_first` selects it
   (default: most significant byte first, like commands). Verify on a module.
4. **The 8-byte HIF header in module memory**: the guide says the header carries group id (8
   bit), opcode (8 bit) and payload length (16 bit) and that it is 4 or 8 bytes; the byte
   order and what the other four bytes hold (probably offsets of control and data buffers) are
   not given. cefi writes `group, op, length (little endian), 0, 0, 0, 0`, the control buffer
   at +8 and the data buffer at `ce_winc_req.data_off` (default: directly after the control
   buffer); the profile sets `data_off` once the real layout is known. The 14.3.1 example only
   shows control buffers; **sends that carry a data buffer (socket send) are unverified**.
5. **The flash side of the updater**: `m2m_wifi_download_mode()` and `spi_flash_*` (how to
   put the module in download mode, flash register map). The protocol parser is complete;
   the backend callbacks are for whoever documents or tests that.
6. **Guessed link defaults** (nothing in the public pages decides them):
   - CRC on the SPI link after a hardware reset (the guide says only "optional"): *probed*,
     not guessed. At boot the service reads clockless register 0x01 without CRC, then with
     CRC, locks in whichever the module answers (`ce_winc.crc_probe` 1 = off, 2 = on) and
     fails with `CE_WINC_ERR_RSP`, `crc_probe = -1`, if neither works.
   - Byte order of 32-bit read data (`rd_lsb_first`, default most significant first): a guess,
     not probed.
   - `boot_ms` (100): invented; rusEFI's driver polls the chip instead.
   - `event_ms` (2000), `retry_ms` (5000): cefi's own timeouts.
7. **Next documentation source for the profile**: Microchip's *WINC1500 IoT Software API
   reference* (shipped as `WINC1500_IoT_SW_APIs.chm` in rusEFI's tree) documents structures
   such as `tstrM2MAPConfig` and the socket calls; the message numbers and layouts of the
   profile should be taken from the published API reference, not from the driver sources. The
   statement above that "the public pages do not give" them refers to the Software Design
   Guide only.
8. Minor ambiguities in the guide, resolved as follows: the DMA write acknowledgement is shown
   as `C7 00 F3` (an extra F3), cefi reads two bytes; the clock-status poll after wake only
   shows the value 0x07, cefi waits for bit 2; the example shows `CA 00 15 04 00` for
   register 0x150400 (an extra byte), cefi sends the 3-byte address `CA 15 04 00` as the
   Command Format table says; a lone data packet is sent as order 3 (last), as the read
   direction shows (F3).

## Tune fields the service needs (page 2, later)
| rusEFI | type | size | units | default |
|---|---|---|---|---|
| (hard-coded `apConfig.au8SSID`) | char[33] | 33 | text | "FOME EFI" |
| `apConfig.u8ListenChannel` | u8 | 1 | channel | 1 |
| `apConfig.u8SecType` (open or not) | u8 | 1 | 0/1 | 1 (open) |
| `apConfig.u8SsidHide` | u8 | 1 | 0/1 | 0 |
| `apConfig.au8DHCPServerIP` | u8[4] | 4 | a.b.c.d | 192.168.1.1 |
| TCP port (hard-coded 17999) | u16 | 2 | port | 17999 |
rusEFI has none of these in the tune (all are constants in wifi_console.cpp); a password is
not supported there (open network) and the guide's WPA fields are not needed.

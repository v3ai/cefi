# Connectivity: USB drives, Bluetooth, Ethernet, WiFi

What cefi has next to the USB serial port TunerStudio uses, which rusEFI file each part
replaces, and what has not been tried on hardware (there is none in the test setup: every
protocol part below is checked on the host against a scripted peer, every register-level
part only compiles).

## USB mass storage (rusEFI `hw_layer/mass_storage`)

The USB device is composite, as rusEFI's: the CDC serial port (interfaces 0 and 1, grouped by
an interface association descriptor so Windows binds its serial driver inside a composite
device) and a mass storage interface (2) with two logical units.

- Core: `ce_msc` (bulk-only transport and the SCSI commands TEST UNIT READY, REQUEST SENSE,
  INQUIRY with the serial number page, MODE SENSE 6 and 10, PREVENT ALLOW, START STOP,
  READ FORMAT CAPACITIES, READ CAPACITY 10, READ 10, WRITE 10, VERIFY 10, SYNCHRONIZE CACHE),
  a state machine fed with bulk packets. Block callbacks may answer "busy" (the SD card's do).
  The 13 cases of the bulk-only specification end in a stall and a phase error where they
  need to; rusEFI's zero-length packet for a command without data is kept.
- LUN 0, "INI Drive": a read-only FAT12 volume computed on the fly (`ce_rdisk`) from
  `ini/cefi.ini` (built into the firmware by `build.sh` as a C array) and a short note.
  rusEFI stores a pre-made zlib-compressed FAT image (16.5k lines) made with zip, 7z and
  mkfs.fat; cefi stores nothing but the files. `tools/mkrdisk.c` writes the same volume to a
  file; `tests/rdisk_test.sh` has `fsck.fat` check it.
- LUN 1, "SD Card": empty until the "SD card as a USB drive" button of the Controller dialog
  (controller command `Z 5 5`, `CE_SYS_MSC_SD`) is pressed with the engine stopped. The SD
  log closes, the card (brought up if it was not) goes to the host, and comes back, with a
  new log file, when the button is pressed again or the engine starts. The card's size is the
  card's own: the CSD register, read once during card start-up (`hw_sd_blocks`); only when
  that cannot be read, the partition table or boot sector of sector 0 is the fallback.
  A request to the card that was still running when the host reset the transport, or the
  card was taken away, is finished first (`ce_msc_lun_quiet`), because the SD driver keeps its
  one request until it is repeated with the same arguments; the card goes back to the logger
  only then.
  **This differs from rusEFI.** There `sdModeSelector` hands the card to the PC whenever USB
  is connected, unless `alwaysWriteSdCard` is set (then logging always wins and the PC never
  sees the card), and the switch waits for the host's running command. cefi gives the card to
  the host only on request, and takes it back when the engine starts without waiting for
  the host to eject the drive: a host that has cached writes of its own can then leave the
  card's file system inconsistent. Hence rusEFI's option, which cefi would need as a tune
  field (see the report: `alwaysWriteSdCard`).
  Throughput is bound by the SPI driver's per-tick budget (100 us of SPI work per millisecond:
  a few hundred kB/s).
- `-DUSB_NO_MSC` builds the plain serial device (the trigger stimulator).

**Not verified without hardware:** enumeration on Windows, Linux and macOS (the descriptors
follow the USB MSC BOT and CDC/IAD specifications), the EP3 FIFO size and halt handling on the
OTG_FS core, SD throughput, hosts that need the Bulk-Only reset, whether cefi.ini opens from
the drive in TunerStudio. Also not verified: the IN endpoint disable sequence (SNAK, INEPNE,
EPDIS, EPDISD, flush) used by the Bulk-Only reset, and whether Windows picks up the composite
descriptor: `bcdDevice` is 2.00 in the mass storage build (1.00 in the CDC-only builds)
because Windows caches descriptors by VID/PID/bcdDevice; a board that enumerated with the old
firmware should be checked once.

## Bluetooth module setup (rusEFI `console/binary/bluetooth.cpp`)

`ce_bt`: HC-05, HC-06, BK3231, JDY-33 and JDY-31 set-up with AT commands (name, PIN, serial
speed), the module's current speed found by trying 115200, 9600, 38400, 2400, 4800, 19200,
57600; after 3 s of a silent link. A state machine for the UART, stepped every millisecond
through four callbacks. It runs on the UART TunerStudio channel (below): `ce_tsch_bt_request()`
arms it, the channel starts it once the link has had no byte for a second (rusEFI: the
TunerStudio thread's read timeout calls `bluetoothSoftwareDisconnectNotify`), and the protocol
pauses on that channel until the setup ends. Not started by any command yet: rusEFI's console
command carries the module type, speed, name and PIN as text, which TunerStudio's `Z` command
cannot; `tsuart_bt_request()` is the entry for it when the tune has fields for these.

## TunerStudio over a UART, several channels (rusEFI `console/binary/tunerstudio_io_serial*.cpp`, `connector_uart_dma.cpp`)

`ce_tsch` (core) is one TunerStudio channel on a byte stream: its own protocol state (`ce_ts`),
receive ring (`ce_ring`, 256 bytes), transmit position, optional Bluetooth setup. Any number run
at once on the same tune (USB, the primary UART, the secondary UART with a Bluetooth module,
Ethernet); a framing or CRC error, a half frame or a blocked transmitter on one does not touch the
others. The driver puts bytes in with `ce_tsch_rx_put()` or, for a circular DMA buffer,
`ce_tsch_dma_sync()` (rusEFI's `copyDataFromDMA`), and `ce_tsch_service()` runs the protocol.

`src/plat/stm32f4/tsuart.c`: USART1-3, UART4/5, USART6 with a circular receive DMA stream (512
bytes, 44 ms at 115200 baud, longer than any TS frame; drained by the main loop on every pass into the 256-byte ring, a full ring leaves the rest in the DMA buffer) and a transmit DMA stream. A board names them in
`board.h`: `BOARD_TS_UART1 { usart, tx, rx }` (primary, speed `uartConsoleSerialSpeed`, default
115200) and `BOARD_TS_UART2` (secondary, speed `tunerStudioSerialSpeed`, default 38400, pins
`binarySerialTx/RxPin` from the tune, whose default is the board's pins
(`tsuart_cfg_defaults()`); a tx pin of 0 means no secondary channel, as in rusEFI; carries the
Bluetooth setup). Bluetooth follows rusEFI's `getBluetoothChannel()`: the secondary channel when the
board has one, else the primary (Proteus: USART2 on D5/D6); the speed restored when no module answers
is the channel's own (console speed on the primary; rusEFI restores `tunerStudioSerialSpeed` there).
A pin code of the tune that names a port above GPIOI is ignored. `./build.sh uart2check` compiles
the secondary path on every board. RAM per channel
about 1.3 kB (the secondary adds the Bluetooth state, 1 kB). Settings now come from
`ce_tsch_cfg_defaults()`; the tune fields are listed in the port report (page 2).

Pins as rusEFI's board files give them (hardware-correct: USART2 TX is PD5, RX PD6):

| Board | rusEFI | cefi |
|---|---|---|
| Proteus (F4) | `TS_PRIMARY_UxART_PORT=UARTD2`, D5 / D6 | `BOARD_TS_UART1 { 2u, D5, D6 }` in proteus-f4 |
| uaEFI121 and the Hellen/alphaX F4 boards | `PRIMARY_COMMUNICATION_PORT_USART2`, D5 / D6 (rusEFI names them the other way round) | `{ 2u, { GPIOD, 5 }, { GPIOD, 6 } }` |
| Hellen 64-pin boards | `PRIMARY_COMMUNICATION_PORT_USART3`, C10 / C11 | `{ 3u, { GPIOC, 10 }, { GPIOC, 11 } }` |
| microRusEFI | pins B10 / B11 (USART3), but `HAL_USE_UART=FALSE`: its SD card shares the DMA | `{ 3u, { GPIOB, 10 }, { GPIOB, 11 } }`; cefi's SD driver uses no DMA, so DMA1 S1/S3 are free (not tried on the board) |
| f407-discovery | secondary `SD3`, C10 / C11 | `BOARD_TS_UART2 { 3u, { GPIOC, 10 }, { GPIOC, 11 } }` |
| miata-ecus | none (USART3 is the wideband's) | none |

Differences from rusEFI: the DMA buffer is drained by polling, not from the half/full transfer
and idle-line interrupts (the vector table stays as it is); the transmit path copies the
response into the channel's own buffer (DMA buffers are separate statics, for the RAM plan's DMA RAM section); a secondary UART that shares a USART or a DMA stream with the primary, or uses USART3 on a board with the on-board wideband, is refused at start; there is no `Serial` (non-DMA) variant. Not tried on
hardware.

## Ethernet (rusEFI `controllers/modules/ethernet_console`, lwIP)

`ce_net`: ARP, IPv4, ICMP echo and one TCP server connection, polled, no heap, written for cefi
from the RFCs. `ce_net_ts_service()` runs the TunerStudio binary protocol on it, port 29001,
address 192.168.10.239/24, MAC C2:AF:51:03:CF:46, one connection at a time, keep-alive 5 s / 1 s
/ 3 probes: all rusEFI's settings (`lwipopts.h`, `ETHERNET_PORT`). lwIP (BSD, in ChibiOS' tree)
was not vendored: it needs `<stdint.h>`, does not build clean under the core's warning set, its
socket API needs an RTOS thread pair, and the raw API polled would still be 40-60 kB for a
link that needs this much. Left out against lwIP: DHCP, UDP, IP fragments, out-of-order
reception (a dropped segment is resent by the peer), selective retransmission.

`src/plat/stm32f4/eth.c` is the F4x7/F4x9 MAC driver (RMII, LAN8742, Nucleo-144 pins). It is
compiled by `./build.sh ethcheck` (part of `all`) and linked with
`FW_DEFS=-DBOARD_ETH ./build.sh fw`; no board of the tree defines `BOARD_ETH` yet because
`nucleo_f429` and `nucleo_f767` are not ported. The F7 needs its own startup, clock and
cache handling (descriptors and buffers in non-cached RAM) which this tree does not have.

**Not verified without hardware:** the MAC/PHY driver in full (RMII is selected while the MAC is held in reset and before its clocks start, as RM0090 asks; clock ranges, pins, descriptor
flags, link negotiation), TunerStudio actually connecting, behaviour with Windows' TCP stack.
The stack itself runs against a scripted client in `tests/test_net.c`.

## WiFi (rusEFI ATWINC1500, `console/wifi_console.cpp`, `wifi_firmware_updater.cpp`)

**Not ported.** rusEFI's `ext/atwinc1500` is Microchip's driver, whose licence (each file's
"\asf_license_start" text) allows use "exclusively with Microchip products" and disclaims
everything else: it cannot be redistributed under cefi's GPL. The module's host interface
(SPI register access, the HIF message formats, its firmware download) is not described in
anything available here besides that driver, so a clean implementation could not be written or
tried without the module and Microchip's documentation. What is ready for it: a WiFi link only needs a byte stream to the TunerStudio
protocol, which is what `ce_net_ts_service()` does for TCP (a `ce_ts` instance fed from, and
answering into, a socket); the firmware updater needs the driver's flash-programming calls.

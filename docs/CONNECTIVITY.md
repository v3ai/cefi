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
  new log file, when the button is pressed again or the engine starts. The card's size is read
  from its first sector (partition table or boot sector): the SPI driver has no card-size
  query. rusEFI switches the same way (`attachMsdSdCard`) from its SD thread.
  Throughput is bound by the SPI driver's per-tick budget (100 us of SPI work per millisecond:
  a few hundred kB/s).
- `-DUSB_NO_MSC` builds the plain serial device (the trigger stimulator).

**Not verified without hardware:** enumeration on Windows, Linux and macOS (the descriptors
follow the USB MSC BOT and CDC/IAD specifications), the EP3 FIFO size and halt handling on the
OTG_FS core, SD throughput, hosts that need the Bulk-Only reset, whether cefi.ini opens from
the drive in TunerStudio.

## Bluetooth module setup (rusEFI `console/binary/bluetooth.cpp`)

`ce_bt`: HC-05, HC-06, BK3231, JDY-33 and JDY-31 set-up with AT commands (name, PIN, serial
speed), the module's current speed found by trying 115200, 9600, 38400, 2400, 4800, 19200,
57600; after 3 s of a silent link. A state machine for the UART, stepped every millisecond
through four callbacks. **Not wired into the firmware**: cefi has no serial TunerStudio channel
yet (only USB), so there is no UART and no console command to start it. When a UART channel
exists: `ce_bt_request()` from a command, `ce_bt_disconnect_notify()` once the link has been
quiet for a second, `ce_bt_poll()` every millisecond.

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

**Not verified without hardware:** the MAC/PHY driver in full (clock ranges, pins, descriptor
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

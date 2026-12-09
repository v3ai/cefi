# The tune layout: three pages

The tune is three byte pages. Pages 1 and 2 are fields of the one `ce_cfg` struct the engine
code reads (`cfg->rev_limit` and `cfg->knock_x` look alike). Page 3 is the Lua script text,
plain bytes that are not in `ce_cfg` (rusEFI also keeps `luaScript` on a TunerStudio page of its
own, `page5_s`, so it does not eat the main page's budget).

| | Page 1 | Page 2 | Page 3 |
|---|---|---|---|
| Holds | the original tune | every new setting and table | the Lua script text (zero-terminated; rusEFI allows 8000 bytes by default, boards up to 48000) |
| Declared in | `src/core/ce_cfg.h` (`CE_CFG_SCALARS`, `CE_CFG_ARRAYS`) | `src/core/ce_p2_<area>.h`, joined by `src/core/ce_cfg2.h` | no fields: one string, `luaScript` of `CE_PAGE3_SIZE - 1` = 8191 bytes (`@LUASIZE@` in `cefi.ini.in`) |
| Size | 4096 bytes (`CE_PAGE_SIZE`), **full** | 20480 bytes (`CE_PAGE2_SIZE`) | 8192 bytes (`CE_PAGE3_SIZE`) |
| Layout number | `CE_CFG_LAYOUT`, field `tune_layout` at 4092 | `CE_CFG2_LAYOUT`, field `tune2_layout` at 8190 | none (text) |
| In RAM | `ce_cfg` members and the page buffer (SRAM) | `ce_cfg` members and the page buffer (CCM) | the page buffer only, in the CCM (the Lua port reads the text from it) |
| TunerStudio | `page = 1` (wire id bytes `00 00` = 0x0000) | `page = 2` (`00 01` = 0x0100) | `page = 3` (`00 02` = 0x0200) |
| Flash record | magic `CEFI`, 4096 bytes | magic `CEF2`, trailing zeros trimmed | magic `CEF3`, trailing zeros trimmed |
| msq2cefi | the `.msq` page 0 | the `.msq` page 1 | the `.msq` page 2: constant `luaScript` |

Page 1's offsets never change (stored tunes and `msq2cefi` depend on them). **New fields go on
page 2.** The ranges that existed before page 2 grew (0 - 8191) never move either.

## Why these sizes

The port branches (electronic throttle, CAN, CAN dashes, smart driver chips, Lua, boards and
presets, GDI, VVT per cam, more ignition, idle and boost tables) need roughly 12 KB of tune
space beyond the first plan. rusEFI's own sizes, for scale: ETB about 1.5 KB, Lua tables and
curves about 2 KB, the Lua script 8000 bytes.

- **Page 2 is 20480 bytes** (`CE_PAGE2_SIZE`): the old 8192 plus 12288 for the new areas (table
  below). A reserved range costs only the TunerStudio page buffer, not `ce_cfg` members:
  `ce_cfg` holds only the fields that are declared, so an area that is not written yet costs 0
  bytes in the two decoded copies (`cfg`, `cand`).
- **Page 3 is the Lua script, 8192 bytes** (`CE_PAGE3_SIZE`), not a field of `ce_cfg`: 8000 bytes
  of text in each of the two `ce_cfg` copies would waste 16 KB, and the Lua port wants the text
  as one string in one place anyway. It is a plain byte buffer (`page3` in `main.c`) the port
  reads. The `.ini` string is `CE_PAGE3_SIZE - 1` bytes, so TunerStudio never writes the last
  byte. A raw `W`/`C` write from another client can still reach byte 8191 (`ce_ts` bounds writes
  by the page size), so `ts_changed` in `main.c` forces it back to 0 after every page-3 write,
  and **the Lua port must read at most `CE_PAGE3_SIZE - 1` bytes** of `page3`. `msq2cefi`
  carries a script of up to 8191 bytes; a longer one is **not carried** (page 3 stays empty and
  the report warns), because a script cut at a line end can compile and then run without its
  later functions (a protection or fuel-cut handler), a silent change on the car.
  rusEFI made the same split (`config_page_5.txt`, `luaScript` on its own page).
- Flash: the tune log is one 128 KB sector (`src/plat/stm32f4`, `ce_store.c`). A record is
  `12 + n` bytes: page 1 is 4108. Pages 2 and 3 are stored **without their trailing zero
  words** (`ce_store_trim`; a shorter record reads back zero-filled, as `ce_store_load` always
  did): page 3 costs the length of the script (a 2 KB script is a 2 KB record, not 8 KB) and
  page 2 costs up to its last used byte. Today `tune2_layout` at byte 8190 makes page 2 8204
  bytes (15 burns per erase); with every area written it is up to 20492 (6 per erase). A burn
  writes one page only, so tuning a page-1 table is about 30 burns per erase. A full sector
  is erased (1-2 s with the CPU stalled, engine stopped) and the other two pages are written
  again from RAM: worst case 4108 + 20492 + 8204 = 32.8 KB, so the sector still holds about
  three full rewrites of everything. Erase wear is no concern (10,000 cycles guaranteed).
- RAM (STM32F405: 128 KB SRAM = 131072 + 64 KB CCM = 65536). The CCM is **CPU-only: no DMA
  can reach it, but interrupts may use it**, so interrupt-filled buffers (the tooth log) belong
  there; DMA buffers (ADC, SPI, UART, SD) stay in SRAM. Numbers are measured firmware builds of
  the in-flight branches against their own bases, not guesses:

  | Item | SRAM | CCM | Source |
  |---|---|---|---|
  | miata-ecus today, to `end` (data + bss, with `cfg` and `cand` at 3932 each, page 1 buffer) | 48996 | | measured on this branch |
  | `page2` 20480 + `page3` 8192 | | 28672 | `main.c`, `.ccm` |
  | port-lua: bss | +6880 | | miata-ecus-lua 53316 against 46436 |
  | port-lua: heap `LUA_HEAP` | | 18432 | **cut from its planned 32-48 KB**, see below |
  | port-lua: stack reserve (`ce_stack_min`) | 36864 | | src/lua/README.md: 30-40 KB estimated on the M4, 48 KB asked for before |
  | port-tslog a02bbfa: bss 68736 against 46436 = +22300 (`tlog` 0x3f70 = 16240, `chk_s` 0x0d30 = 3376, rest 2684) | +6060 | +8120 | `tlog` moves to the CCM (interrupts fill it, nothing DMAs it), **halved from 16240 to 8120** to make room for the sensor layer (next row); **needs sign-off before port-tslog merges: it builds with CE_TL_BUFS=2 instead of rusEFI's 4 buffers, or another lever (Lua heap, stack reserve) must give the 8 KB** |
  | sensor layer (`sens_rt`, `ce_sensrt`: registry, ~75 sensors, converters, 24 ADC subscriptions, a settings copy; port-sensors integrated) | | +8136 | measured on the F4 build: `eng` is unchanged in size because `eng.sr` is a pointer; `sens_rt` is a separate object in the CCM (`main.c`, cleared at start-up; interrupts use it for the vehicle speed edge) |
  | port-diag: bss 51436 against 46436 (`eng` 0x6614 against 0x528c) | +5000 | | measured |
  | etb + can + candash + chips run-time state (none is in a firmware yet) | +8192 | | estimate: 2 KB + 3 KB + 1 KB + 2 KB; replace by the measured number at each merge |
  | `cfg` + `cand` grown from 3932 to `CE_CFG_MAX_BYTES` 11264 each | +14664 | | `ce_cfg2.h` |
  | **Total** | **126656** of 131072 (stack included), 4416 spare | **63360** of 65536, 2176 spare (measured on the integrated tree: `.ccm` 63360) | |

  - **Where the space comes from.** The whole machine is 192 KB and these items do not all fit
    at their first-planned sizes (with the old 48 KB stack, 49152 + 48996 + 22300 + 5000 + 6880 =
    132328 > 131072 before one page-2 field). The cuts, in order: `tlog` to the CCM (16 KB
    moved out of SRAM); the Lua stack reserve from 48 to 36 KB; `CE_CFG_MAX_BYTES` from 16900
    to 11264 (the declared part of page 2 is at most about 7 KB; the 20 KB page is mostly
    reserved range that is not a `ce_cfg` member); the Lua heap from 32 to 18 KB, because the
    CCM holds pages 2 and 3, `tlog` and the heap and nothing else. 18 KB runs small scripts
    (rusEFI's own examples are 1-3 KB of text). If a script needs more heap, the levers are:
    halve the tooth log again (4 KB), or `cand` into the CCM (needs 11 KB of CCM: only when `tlog`
    is halved), or the stack reserve down toward 30 KB once the real depth is measured on
    the M4. The software-knock FFT and window buffers (port-diag: 8 KB + 4 KB, not wired)
    are **not budgeted**: the ADC sample window is DMA and needs SRAM; it will have to take
    the 4416 spare plus whatever the ETB/CAN estimate leaves.
  - `page2` and `page3` are in the CCM (`stm32f405vg.ld` has the `CCM` region and the `.ccm`
    NOLOAD section; `main.c` marks the buffers `__attribute__((section(".ccm")))` and clears
    them at start-up, because NOLOAD is not zeroed). No DMA touches them (the tuner link,
    flash programming and the decoder read them with the CPU). The tslog merge marks `tlog`
    the same way; port-lua's default of `LUA_HEAP=49152` fails to link ("region CCM
    overflowed") and its merge must set 18432 in `build.sh` and its docs.
  - `sizeof(ce_cfg)` is 3932 now; every declared page-2 field adds its bytes twice (`cfg` and
    `cand`). `CE_CFG_MAX_BYTES` is checked by a test.
  - It is checked at link time: `./build.sh fw` links every firmware a second time with
    `--defsym=ce_stack_min=36864` and a stand-in object (`build/fw/<board>/budget/`) holding
    each branch's measured bss above (named `sa_<branch>_*`), the `tlog` in the CCM, the Lua
    heap, and `cfg` + `cand` grown to `CE_CFG_MAX_BYTES`; it fails if that does not fit. It is
    the real merged total, not only the Lua part. **When a branch merges, its real bss replaces
    its stand-in: delete that branch's lines in `build.sh`** (and set the real number in
    the table). The Lua merge builds with `LUA_FW=1`, which links the real Lua and drops the
    two Lua stand-ins (`sa_lua_*`) from the budget link, so Lua is not counted twice;
    `LUA_HEAP` must be 18432 there.
- A bigger page 2 is a one-number change (`CE_PAGE2_SIZE`) and needs no layout bump: a stored page
  2 that is shorter reads with the rest zero. The `spare` area is the headroom: 1024 bytes
  unassigned. Another 4096 bytes beyond it costs 4 KB of RAM.

## Adding a field

**Page 2** (use this): pick your area (the table below), open `src/core/ce_p2_<area>.h`, and add
to the area's lists, inside the area's byte range. Offsets are relative to the start of page 2.

```c
#define CE_P2_KNOCK_SCALARS(X) \
 X(knock_x, S16, 0, "dB", "0.1", "0", "100", 1, "")
#define CE_P2_KNOCK_ARRAYS(X) \
 X(knock_tab, S16, 16, 8, 8, "%", "0.1", "0", "100", 1)
```

- Scalar: `X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")`. Array:
  `X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)`. Types `U08 S08 U16 S16
  U32`; 16- and 32-bit fields are aligned. A non-empty option list makes the field a list.
  A table's values are stored row by row. Field names are unique over both pages.
- **No float type: fields are scaled integers.** rusEFI's float settings (ETB PID gains, Lua
  script tables and curves, the AEM alpha, bias curves) are stored as `S16` / `U16` / `U32`
  with a scale chosen per field, `scale` being the real value of one count (`"0.01"`, `"0.0001"`,
  `"0.1"`): the engine code reads `c->field * scale` in single precision, as page 1 does. Pick the
  scale so the range of `lo`..`hi` fits the type with the resolution the feature needs (a gain of
  0..655 with 0.01 is a `U16`; a ratio that needs 7 digits is a `U32` with scale `1e-6`). The
  area sizes in the table below were counted with 2 bytes (`S16`) per float, 4 where a `U32` is
  needed; `msq2cefi` divides by the scale on import. No `F32` type is planned: it would need a
  decoder, `mkini` and `msq2cefi` change, and a float member is not portable to a stored
  record on a platform with another float format. A script table that must keep a full float
  can be two `S16` (integer and fraction) or a `U32` fixed point.
- The field becomes a `ce_cfg` member, is decoded and encoded little-endian at its offset, is
  range-checked against `lo`/`hi` by `ce_cfg_check`, and appears in `ce_cfg_fields` (with `page` = 1),
  the `.ini` (`./build.sh ini`: constants in `page = 2`, and a dialog `setP2<area>` for the
  area's scalars) and the `msq2cefi` output.
- Defaults: `ce_p2_<area>_defaults(c)` in `ce_p2_<area>.c` (the struct is zero first).
- Checks beyond the ranges (bins ascend, lists valid, cross-field rules): `ce_p2_<area>_check(c)`
  returns a short reason or 0. Check bins only when the feature is on, as `ce_cfg.c` does.
- A table or curve editor, menu entries and gauges are written by hand in `tools/cefi.ini.in`
  (they name the fields; a table's bins and values may be on either page).
- A rusEFI setting: map it in `tools/msq2cefi.c` with `store`, `copy_num`, `map_curve`, `map_table`
  exactly as for page 1 (they find a field on either page). A constant of the input named like a
  page-2 field is carried over as it is.
- Tests: add checks in a `tests/test_<area>.c` (register it in `tests/main.c` and `tests/t.h`).
  `tests/test_page2.c` already checks that every field is inside its area and nothing overlaps.
- Nothing else: no change to storage, the TunerStudio protocol or `main.c`.

A field added in free space needs no layout bump (an older tune reads it as 0, or as its range's
check allows: make 0 a valid value, or set the default in `ce_p2_<area>_defaults` and have the
check accept the old value). **Bump `CE_CFG2_LAYOUT`** only when a page-2 field moves or changes
meaning; a stored page 2 of another layout is replaced by the factory page 2 (page 1 is kept).

**Page 1**: only for a field that must live beside existing ones and fits in a gap of
`CE_CFG_SCALARS` / `CE_CFG_ARRAYS` (about 196 bytes are left in small gaps; nothing existing may
move). Same form, offsets within 0..4095, `tune_layout` (4092) and `year_preset` (4094) fixed.

## Output channels

The channel block (`CE_OCH_SIZE` = 1024 bytes) feeds TunerStudio, the SD log (`ce_mlg.c`, which
logs every channel in `ce_och_fields`) and CAN. Bytes 0-127 are the base list `CE_OCH_FIELDS` in
`ce_engine.h`. Bytes 128-1023 are split between the areas: add to the area's
`CE_P2_<AREA>_OCH(X)` list (`X(name, type, offset, "units", "scale", digits)`, offset absolute in
the block, inside the area's channel range) and fill the bytes in `ce_p2_<area>_och(e, b)`; the
engine calls it from `ce_engine_och`. The `.ini` outputs and datalog entries come from the same
list. Bytes not claimed read as zero. 1024 bytes is rusEFI's order of size; one `O` read
returns the whole block (`CE_TS_TXMAX` 1100, `CE_TS_OCHMAX` 1024, the USB transmit buffer),
so a bigger block needs those three raised together with `CE_OCH_SIZE` and the signature.

## Reserved ranges

Each area owns these bytes of page 2 and of the channel block. Stay inside your range (the layout
test fails otherwise); ask before borrowing from a neighbour.

| Area | File | Page 2 bytes | Size | Output channels | Size |
|---|---|---|---|---|---|
| Knock | `ce_p2_knock` | 0 - 1023 | 1024 | 128 - 175 | 48 |
| Ignition | `ce_p2_ign` | 1024 - 2303 | 1280 | 176 - 223 | 48 |
| Idle | `ce_p2_idle` | 2304 - 3327 | 1024 | 224 - 271 | 48 |
| Protections (limp, oil, launch, DFCO, shift) | `ce_p2_prot` | 3328 - 4351 | 1024 | 272 - 335 | 64 |
| Sensors | `ce_p2_sens` | 4352 - 5375 | 1024 | 336 - 383 | 48 |
| Fuel 2 (LTFT, blends, second tables, injection timing) | `ce_p2_fuel2` | 5376 - 6911 | 1536 | 384 - 447 | 64 |
| Boost | `ce_p2_boost` | 6912 - 7679 | 768 | 448 - 479 | 32 |
| Tooth / composite logger | `ce_p2_log` | 7680 - 7807 | 128 | 480 - 495 | 16 |
| Instant rpm / misc | `ce_p2_misc` | 7808 - 8063 | 256 | 496 - 511 | 16 |
| System and demonstration | `ce_p2_sys` | 8064 - 8191 | 128 | none | 0 |
| Electronic throttle (2 throttles, pedal map, PID, bias tables, autocal, sensor calibration) | `ce_p2_etb` | 8192 - 10239 | 2048 | 512 - 607 | 96 |
| CAN core (buses, bit rates, OBD, CAN sensors, CAN VSS) | `ce_p2_can` | 10240 - 11007 | 768 | 608 - 671 | 64 |
| CAN dashes and devices (protocol selectors, AEM / MS io box, IMU) | `ce_p2_candash` | 11008 - 11519 | 512 | 672 - 735 | 64 |
| Smart driver chips (TLE8888, TLE9104, MC33810, L9779, TLE6240: settings and pins) | `ce_p2_chips` | 11520 - 12287 | 768 | 736 - 799 | 64 |
| Lua (settings, 4 script tables, 6 script curves, names; the text is page 3) | `ce_p2_lua` | 12288 - 14591 | 2304 | 800 - 863 | 64 |
| Boards and engine presets (pin assignments) | `ce_p2_boards` | 14592 - 15103 | 512 | 864 - 879 | 16 |
| GDI and high-pressure pump | `ce_p2_gdi` | 15104 - 15871 | 768 | 880 - 927 | 48 |
| VVT per cam (intake / exhaust, per bank: tables, targets, PID) | `ce_p2_vvt` | 15872 - 16895 | 1024 | 928 - 991 | 64 |
| More ignition tables (extends Ignition) | `ce_p2_ign2` | 16896 - 17919 | 1024 | none | 0 |
| More idle tables (extends Idle) | `ce_p2_idle2` | 17920 - 18431 | 512 | none | 0 |
| More boost tables (extends Boost) | `ce_p2_boost2` | 18432 - 19455 | 1024 | none | 0 |
| Spare (headroom, unassigned) | `ce_p2_spare` | 19456 - 20479 | 1024 | none | 0 |

The Sensors area uses page-2 bytes 4352 - 4782 (190 fields; the rest of its 1024 is free) and output channels 336 - 380. Its fields carry rusEFI's names (`clt_tempC_1`, `oilPressure_v1`, `tpsMax`, ...), scaled integers where rusEFI has floats; `sens_en` (offset 4352) switches the whole layer on, `sens_use_*` let it replace the engine's own readings.

Output channel bytes 992 - 1023 are unassigned. The areas for which the sizes were estimated
(each from its branch's tune-field report and rusEFI's `rusefi_config.txt`):

- ETB: rusEFI is about 1.5 KB for two throttles, the pedal map, PID x3 (20 bytes each), bias
  tables, autocal and the sensor calibrations; 2048 leaves room for more.
- Lua: 8 settings (32 bytes) with 8 names of 16 (128), 6 curves (2 x 16 points, 4 x 8, 512
  bytes of floats) with names (96), 4 tables (3 x 8x8 and 8x10 floats, 1088) with their bins
  (about 150) and names (64), the VIN (17) and the CAN switches: about 2.1 KB, 2304 reserved.
- CAN: baud and listen for 3 buses, nbuses, read/write enables, VIN (18) and calibration id
  (17), the CAN sensors and CAN VSS. Dashes: protocol selector, AEM x N (type, id, id), alpha,
  IMU type, MS io box id / period / bus.
- Chips: mode and enable bytes, MC33810 currents and dwell, TLE9104 settings, and the pins.
- Knock and misfire (about 900 bytes of the 1024 in `ce_p2_knock`) and the other first-wave
  areas stay as they were.


`ce_p2_sys` holds `tune2_layout` (8190, never moves) and the `demo_*` fields (bytes 8064 - 8091)
that exercise every kind of page-2 field for the tests; delete the demos once real fields cover
the same cases. Stored tunes keep the demo values in those bytes, so **8064 - 8091 stay reserved
after the demos are deleted**: reuse them for a real field only together with a bump of
`CE_CFG2_LAYOUT` (an older page 2 is then refused and replaced by the factory page 2). The
area table lives in `ce_cfg2.c` (`ce_p2_areas`) and is what the `.ini` generator and the tests
use. If an area runs out, give it the `spare` bytes (shrink `ce_p2_spare`, extend the area into
them only if they are adjacent, otherwise add a `<area>2` area as `ign2` / `idle2` / `boost2`
do), or grow `CE_PAGE2_SIZE` and put the new bytes at the end of the page (do not move another
area's range). Adding an area: copy a `ce_p2_<area>.[ch]` skeleton, add it to `ce_cfg2.h` (the
include, the three lists, `CE_P2_NAREAS`) and `ce_cfg2.c` (`ce_p2_areas`, defaults, check, och).

## Platform ports (F7, H7, others)

`ce_store_save` and `hw_tune_save` read `pages[]` and `sizes[]` for **all `CE_STORE_NPAGES`
(3) pages**: a platform whose `main.c` still has two-element arrays reads past their end
(undefined behaviour no compiler reports). On the stm32f7 and stm32h7 / stm32common branches,
when they gain page 2: declare `page2` and `page3`, load them with `hw_tune_load(1, ...)` and
`(2, ...)`, declare `pages[CE_STORE_NPAGES]` and `sizes[CE_STORE_NPAGES]` (as the F4 `main.c`
does), fill the page 3 handle of `ce_ts_hooks` (`h.page[2]`, `h.page_size[2]`), zero the buffers
at start-up (`ce_store_trim` for the page 2 and 3 sizes), and keep the `ce_cfg2_decode` /
`ce_cfg_check` pair in the burn hook. The F7 and H7 have far more RAM (the H7's TCM and AXI),
so the CCM placement is F4-only: there the buffers are ordinary statics.

## Storage and the protocol, briefly

- Flash (`src/core/ce_store.c`, used by `hw_tune_save` / `hw_tune_load`): each burn appends one
  CRC-checked record for one page; the newest valid record of each page wins; a damaged or torn
  record falls back to the older one of the same page. A page-2 or page-3 record may be shorter
  than its page (`ce_store_trim`: trailing zero words are not stored; they read back as zero),
  and page 3 has no layout number or check: any stored script loads. A tune stored before page
  2 existed is a page 1 record: it loads, and page 2 starts from the factory values; no page-3
  record is an empty script. A damaged or other-layout
  page 2 is replaced by the factory page 2 and never costs page 1 (`ce_cfg_load`).
- Storing: a burn appends one record. When the sector is full it is erased and the *other two* pages
  are written again from the RAM page buffers, not from flash, so edits in those buffers that were
  not burned yet (and edits `apply_page` refused) are burned with it. If the other pages cannot
  fit beside the one being burned, the save is refused before anything is erased. The walk of the
  log steps over every record with a valid magic by its length, so a damaged older record cannot
  hide the newer ones. `ts_burn` refuses (busy) when the RAM pair fails `ce_cfg_check`, so a full
  sector never burns a known-bad page. Page 1 is read only from a record of exactly 4096 bytes
  (an older firmware's shorter CEFI record is ignored); a shorter page-2 record is zero-filled.
- Downgrade: older firmware walks the sector at a fixed 4108-byte stride. Once a `CEF2` record
  (8204 bytes) is in the log, that walk falls out of step and may load an older page-1 record.
  After running this firmware, erase the tune sector (or re-burn the tune) before going back to
  older firmware.
- Signature: `CE_SIGNATURE` (`ce_version.h`) spells out the page sizes and the output channel
  block (`p4096+20480+8192 och1024`); change it with them (a test checks), so TunerStudio sees a
  mismatch instead of reading page ids an old firmware does not know.
- Page-2 factory values must pass `ce_cfg_check` beside any valid page 1: an accepted page 1 is
  judged together with the factory page 2, so a default that conflicts with a user's page 1 (an
  output pin already used by a page-1 aux output, a feature that needs another setting) would
  refuse their whole page 1 on upgrade. Default pins to 0 (none) and features to off.
- Year presets: the TunerStudio year button (`ce_cfg_preset_pages`) encodes pages 1 and 2 (page 3, the script, is not part of a preset and is left as it is). Whenever
  page 2 is not the stored one (no page-2 record, or it was refused), it is the factory page 2
  built like page 1's: the board hook, the year preset, then the board hook again (a preset restarts page 2 from its defaults) (the refused page 1's `year_preset`, or
  the accepted page 1's) applied. `ce_cfg_load` builds that tune in a scratch `ce_cfg` and copies
  only the page-2 members (`ce_cfg2_copy`), so page 1 is untouched. A port may therefore set
  board- and year-specific page-2 values in the board hook and `ce_cfg_preset`.
- TunerStudio (`ce_ts.c`): `R`, `C`, `B`, `k` take the page identifier in their first argument:
  the two bytes of the `.ini`'s `pageIdentifier` as sent, read little-endian as rusEFI does.
  `"\x00\x00"` is 0x0000 (page 1), `"\x00\x01"` is 0x0100 (page 2, `CE_TS_PAGE_ID(1)`) and
  `"\x00\x02"` is 0x0200 (page 3, the Lua script). Offsets restart in each page; any other id
  answers "out of range". The `.ini` declares `nPages = 3`, per-page sizes, the identifiers and the per-page commands. TunerStudio burns each
  page it changed with its own `B`. `tests/tools/tsid_check.c` (run by `msq2cefi_test.sh`) reads
  the identifiers from `ini/cefi.ini` and drives R, C, k and B with them on all three pages.
  Page 3 changes do not touch `ce_cfg` (the engine port reads the text from the page buffer).
- Adding page 4 later: `CE_STORE_NPAGES`, `CE_TS_NPAGES`, `CE_NPAGES`, a new magic, the `.ini`
  `nPages` lists and one `ce_cfg_page_size` case; `ce_store_save` and `ce_ts` are generic.

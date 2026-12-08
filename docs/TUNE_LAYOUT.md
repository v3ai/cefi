# The tune layout: two pages

The tune is two byte pages, both in the one `ce_cfg` struct the engine code reads
(`cfg->rev_limit` and `cfg->knock_x` look alike).

| | Page 1 | Page 2 |
|---|---|---|
| Declared in | `src/core/ce_cfg.h` (`CE_CFG_SCALARS`, `CE_CFG_ARRAYS`) | `src/core/ce_p2_<area>.h`, joined by `src/core/ce_cfg2.h` |
| Size | 4096 bytes (`CE_PAGE_SIZE`), **full** | 8192 bytes (`CE_PAGE2_SIZE`) |
| Layout number | `CE_CFG_LAYOUT`, field `tune_layout` at 4092 | `CE_CFG2_LAYOUT`, field `tune2_layout` at 8190 |
| TunerStudio | `page = 1` (protocol page id 0) | `page = 2` (protocol page id 1) |
| Flash record | magic `CEFI`, 4096 bytes | magic `CEF2`, 8192 bytes |

Page 1's offsets never change (stored tunes and `msq2cefi` depend on them). **New fields go on
page 2.**

## Why 8192 bytes

- Flash: the tune log is one 128 KB sector (`src/plat/stm32f4`, `ce_store.c`). A page 2 record is
  8204 bytes, a page 1 record 4108: roughly ten burns of both pages (up to 15 of page 2 alone) per erase, and a full-sector
  erase rewrites both pages. Erase wear is no concern (10,000 cycles guaranteed).
- RAM (STM32F405: 128 KB SRAM + 64 KB CCM, firmware bss was ~46 KB): page 2 costs the 8192-byte
  page buffer plus about 8 KB in each of the two decoded `ce_cfg` copies (`cfg`, `cand`),
  about 24 KB in all, so about 70 KB of 128 KB, with the linker's 4 KB stack check intact.
- A bigger page 2 is a one-number change (`CE_PAGE2_SIZE`) and needs no layout bump: a stored page
  2 that is shorter reads with the rest zero. 16384 would cost another ~24 KB of RAM.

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

The channel block (`CE_OCH_SIZE` = 512 bytes) feeds TunerStudio, the SD log (`ce_mlg.c`, which
logs every channel in `ce_och_fields`) and CAN. Bytes 0-127 are the base list `CE_OCH_FIELDS` in
`ce_engine.h`. Bytes 128-511 are split between the areas: add to the area's
`CE_P2_<AREA>_OCH(X)` list (`X(name, type, offset, "units", "scale", digits)`, offset absolute in
the block, inside the area's channel range) and fill the bytes in `ce_p2_<area>_och(e, b)`; the
engine calls it from `ce_engine_och`. The `.ini` outputs and datalog entries come from the same
list. Bytes not claimed read as zero.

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

`ce_p2_sys` holds `tune2_layout` (8190, never moves) and the `demo_*` fields that exercise every
kind of page-2 field for the tests; delete the demos once real fields cover the same cases. The
area table lives in `ce_cfg2.c` (`ce_p2_areas`) and is what the `.ini` generator and the tests
use. If an area runs out, grow `CE_PAGE2_SIZE` and give it the new bytes at the end of the page
(do not move another area's range).

## Storage and the protocol, briefly

- Flash (`src/core/ce_store.c`, used by `hw_tune_save` / `hw_tune_load`): each burn appends one
  CRC-checked record for one page; the newest valid record of each page wins; a damaged or torn
  record falls back to the older one of the same page. A tune stored before page 2 existed is a
  page 1 record: it loads, and page 2 starts from the factory values. A damaged or other-layout
  page 2 is replaced by the factory page 2 and never costs page 1 (`ce_cfg_load`).
- TunerStudio (`ce_ts.c`): `R`, `C`, `B`, `k` take the page id (0 or 1) in their first argument;
  offsets restart in each page; any other id answers "out of range". The `.ini` declares
  `nPages = 2`, per-page sizes, `pageIdentifier = "\x00\x00", "\x00\x01"` and the per-page
  commands. TunerStudio burns each page it changed with its own `B`.

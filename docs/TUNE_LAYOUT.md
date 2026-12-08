# The tune layout: two pages

The tune is two byte pages, both in the one `ce_cfg` struct the engine code reads
(`cfg->rev_limit` and `cfg->knock_x` look alike).

| | Page 1 | Page 2 |
|---|---|---|
| Declared in | `src/core/ce_cfg.h` (`CE_CFG_SCALARS`, `CE_CFG_ARRAYS`) | `src/core/ce_p2_<area>.h`, joined by `src/core/ce_cfg2.h` |
| Size | 4096 bytes (`CE_PAGE_SIZE`), **full** | 8192 bytes (`CE_PAGE2_SIZE`) |
| Layout number | `CE_CFG_LAYOUT`, field `tune_layout` at 4092 | `CE_CFG2_LAYOUT`, field `tune2_layout` at 8190 |
| TunerStudio | `page = 1` (wire id bytes `00 00` = 0x0000) | `page = 2` (wire id bytes `00 01` = 0x0100) |
| Flash record | magic `CEFI`, 4096 bytes | magic `CEF2`, 8192 bytes |

Page 1's offsets never change (stored tunes and `msq2cefi` depend on them). **New fields go on
page 2.**

## Why 8192 bytes

- Flash: the tune log is one 128 KB sector (`src/plat/stm32f4`, `ce_store.c`). A page 2 record is
  8204 bytes, a page 1 record 4108: roughly ten burns of both pages (up to 15 of page 2 alone) per erase, and a full-sector
  erase rewrites both pages. Erase wear is no concern (10,000 cycles guaranteed).
- RAM (STM32F405: 128 KB SRAM + 64 KB CCM, firmware bss was ~46 KB): page 2 costs the 8192-byte
  TunerStudio page buffer and the extra members in the two decoded `ce_cfg` copies (`cfg`, `cand`; `cand` doubles as the load-time scratch tune).
  Loading uses no buffer of its own: `ce_cfg_load` decodes the stored page 2 straight into the
  tune and `ce_cfg2_zero` / `ce_cfg2_defaults` restore it, so nothing is held after boot. When
  page 2 is full `ce_cfg` is about 12 KB, so `cfg` + `cand` + both page buffers are about
  36 KB, and bss stays near 75 KB of the 128 KB SRAM with the linker's 4 KB stack check intact
  (the engine struct, 21 KB, grows with the ports). The 64 KB CCM is free if `cand` or the page
  buffers need to move (the DMA/interrupt code does not touch them).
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

`ce_p2_sys` holds `tune2_layout` (8190, never moves) and the `demo_*` fields (bytes 8064 - 8091)
that exercise every kind of page-2 field for the tests; delete the demos once real fields cover
the same cases. Stored tunes keep the demo values in those bytes, so **8064 - 8091 stay reserved
after the demos are deleted**: reuse them for a real field only together with a bump of
`CE_CFG2_LAYOUT` (an older page 2 is then refused and replaced by the factory page 2). The
area table lives in `ce_cfg2.c` (`ce_p2_areas`) and is what the `.ini` generator and the tests
use. If an area runs out, grow `CE_PAGE2_SIZE` and give it the new bytes at the end of the page
(do not move another area's range).

## Storage and the protocol, briefly

- Flash (`src/core/ce_store.c`, used by `hw_tune_save` / `hw_tune_load`): each burn appends one
  CRC-checked record for one page; the newest valid record of each page wins; a damaged or torn
  record falls back to the older one of the same page. A tune stored before page 2 existed is a
  page 1 record: it loads, and page 2 starts from the factory values. A damaged or other-layout
  page 2 is replaced by the factory page 2 and never costs page 1 (`ce_cfg_load`).
- Storing: a burn appends one record. When the sector is full it is erased and the *other* page
  is written again from the RAM page buffer, not from flash, so edits in that buffer that were
  not burned yet (and edits `apply_page` refused) are burned with it. If the other page cannot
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
  block (`p4096+8192 och512`); change it with them (a test checks), so TunerStudio sees a
  mismatch instead of reading page ids an old firmware does not know.
- Page-2 factory values must pass `ce_cfg_check` beside any valid page 1: an accepted page 1 is
  judged together with the factory page 2, so a default that conflicts with a user's page 1 (an
  output pin already used by a page-1 aux output, a feature that needs another setting) would
  refuse their whole page 1 on upgrade. Default pins to 0 (none) and features to off.
- Year presets: the TunerStudio year button (`ce_cfg_preset_pages`) encodes both pages. Whenever
  page 2 is not the stored one (no page-2 record, or it was refused), it is the factory page 2
  built like page 1's: the board hook, the year preset, then the board hook again (a preset restarts page 2 from its defaults) (the refused page 1's `year_preset`, or
  the accepted page 1's) applied. `ce_cfg_load` builds that tune in a scratch `ce_cfg` and copies
  only the page-2 members (`ce_cfg2_copy`), so page 1 is untouched. A port may therefore set
  board- and year-specific page-2 values in the board hook and `ce_cfg_preset`.
- TunerStudio (`ce_ts.c`): `R`, `C`, `B`, `k` take the page identifier in their first argument:
  the two bytes of the `.ini`'s `pageIdentifier` as sent, read little-endian as rusEFI does.
  `"\x00\x00"` is 0x0000 (page 1) and `"\x00\x01"` is 0x0100 (page 2, `CE_TS_PAGE_ID(1)`).
  Offsets restart in each page; any other id answers "out of range". The `.ini` declares
  `nPages = 2`, per-page sizes, the identifiers and the per-page commands. TunerStudio burns each
  page it changed with its own `B`. `tests/tools/tsid_check.c` (run by `msq2cefi_test.sh`) reads
  the identifiers from `ini/cefi.ini` and drives R, C, k and B with them.

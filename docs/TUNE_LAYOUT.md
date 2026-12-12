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
| In RAM | `ce_cfg` members only (CCM): the one decoded copy | the same copy | **not resident on the F405**: read from its flash record, edited in the big buffer (`CE_BB_LUA_EDIT`); resident on the F7, H7 and AT32 (`CE_PAGE3_SIZE` per board) |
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
  bytes in the one decoded copy (`cfg`).
- **Page 3 is the Lua script, 8192 bytes** (`CE_PAGE3_SIZE`), not a field of `ce_cfg`: 8000 bytes
  of text in `ce_cfg` would waste 8 KB, and the Lua port wants the text
  as one string in one place anyway. On the F405 it is **not resident**: it is read from its flash record and edited in the big
  buffer (`ts_page_write` in `main.c`); the F7, H7 and AT32 keep a plain byte buffer (`page3`). The `.ini` string is `CE_PAGE3_SIZE - 1` bytes, so TunerStudio never writes the last
  byte. A raw `W`/`C` write from another client can still reach byte 8191 (`ce_ts` bounds writes
  by the page size), so `ts_page_write` in `main.c` forces it back to 0 after every page-3 write,
  and **the Lua port must read at most `CE_PAGE3_SIZE - 1` bytes** of the script. `msq2cefi`
  carries a script of up to 8191 bytes; a longer one is **not carried** (page 3 stays empty and
  the report warns), because a script cut at a line end can compile and then run without its
  later functions (a protection or fuel-cut handler), a silent change on the car.
  rusEFI made the same split (`config_page_5.txt`, `luaScript` on its own page).
- Flash: the tune log is **two 128 KB sectors, A and B** (F405: sectors 10 and 11, `ce_store.c`,
  `ce_store2_*`; `stm32f405vg.ld` has `FLASH` 768K so the code never reaches them; the code is
  183 KB today, about 260 KB with Lua). Each sector starts with a sequence word `0xCE5E0000 |
  generation` and then the record log. A record is `12 + n` bytes: page 1 is 4108. Pages 2 and 3
  are stored **without their trailing zero words** (`ce_store_trim`; a shorter record reads back
  zero-filled, as `ce_store_load` always did): page 3 costs the length of the script (a 2 KB script
  is a 2 KB record, not 8 KB) and page 2 costs up to its last used byte. Today `tune2_layout` at
  byte 8190 makes page 2 8204 bytes; with every area written it is up to 20492. A burn writes one
  page only, so tuning a page-1 table is about 30 burns per sector. When the active sector is full
  the **other sector is erased** (1-2 s with the CPU stalled, engine stopped), the newest valid
  record of every other page is **copied from flash to flash**, the new record is appended, and
  last the spare's sequence word (generation + 1) is programmed: that is the commit. A power cut at
  any word leaves the old sector as the tune, whole (`tests/test_store2.c` cuts at every word of
  a compaction). Nothing of a page is kept in RAM for this, so a page that lives only in flash (the
  script on the F405) survives, and an edit that was not burned is not burned along with another
  page (the old single-sector log rewrote the other pages from the caller's RAM copies). Worst
  case 4108 + 20492 + 8204 = 32.8 KB of 131068 per sector. A log written by the first firmware
  (sector 11 only, records from offset 0, no sequence word) is read as generation 0 and is
  upgraded by the first compaction (into sector 10); the downgrade note below applies.
- RAM (STM32F405: 128 KB SRAM = 131072 + 64 KB CCM = 65536). **The tune exists once**: `cfg`, the
  decoded `ce_cfg`, is the only copy of pages 1 and 2 (there is no `cand`, no page-1 buffer and
  no page-2 buffer). TunerStudio's pages and the flash records are encoded from it on the way and
  edits are decoded into it as they come (`ce_tune.c`, see the header for the rules: every element
  stays within its limits, restart fields change only with the engine stopped, interrupts never
  read the tune). **A field costs its declared bytes once**; the reserved ranges of the 20 KB page
  cost nothing. Each area has a budget (`CE_P2_<AREA>_BUDGET`), and page 1's declared bytes plus
  the budgets must fit `CE_CFG_RAM_MAX` (18432 on the F405, `ce_cfg2.h`; rusEFI's
  `persistent_config` is 17680): a test checks it, and the budget link below grows `cfg` to it.
  Placement is `src/plat/stm32f4/board_ram.h`: `CE_RAM_CPU` is the CCM (CPU only: **no DMA can
  reach it, interrupts may use it**; `.ccm` is NOLOAD, so `main()` initialises what lives there),
  `CE_RAM_DMA` is the SRAM. Nothing in a `CE_RAM_CPU` object is ever a DMA source or target.
  Numbers are measured, from `./build.sh fw` and the ARM sizes of each branch against its own
  base; the table is the plan's, with every branch merged, the worst board (smart chips present),
  and the tune at its cap:

  **CCM, 65536 (CPU only)**

  | Item | Bytes | |
  |---|---:|---|
  | `cfg`, the one tune (cap `CE_CFG_RAM_MAX`; 4364 today) | 18432 | cap |
  | `tune` (`ce_tune`: the 1024-byte hold, **64 ranges** (plan: 32), counters) | 1572 | measured (see below) |
  | `eng` (`ce_engine` 21188 (+52 for the MAP window dedupe at step 4b); **moved here at step 3**) + diag's 5000 inside `ce_trig` | 26188 | measured |
  | `sens_rt` (`ce_sensors` 7304 + `ce_scfg` 808 + 20 with the 4-byte settings hash, + 444 for the step 4b state: `ce_mapavg` 232, `ce_gear` 108, the Rpm and VehicleSpeed stand-ins, flags) | 8576 | measured |
  | Lua runtime (`ce_lua_eng` 7328 minus the settings now in the tune) | 4716 | measured |
  | Lua heap, region 1 (what is left) | about 6800 | |

  **SRAM, 131072**

  | Item | Bytes | |
  |---|---:|---|
  | core and platform statics (today `end` is 20564 with the big buffer; the rest of the row is the branches below) | 12352 | measured |
  | big buffer `bb` (`ce_bigbuf.c`: tooth log 2 x 4024, trigger scope, Lua edit buffer, trigger-check scratch) | 8192 | design |
  | diag 2500, tslog 2684, ignidle 2160, fuel2 + LTFT trims 2636, etb 1428, can 4556, candash 528 | 16492 | measured |
  | smart chips (worst board; miata-ecus 0) 1600, drv-io 3492, drv-sens 1208, gdi 450 | 6750 | measured |
  | trigio 592 + engine sniffer 5076 (rusEFI `WAVE_LOGGING_SIZE` 5000) | 5668 | measured |
  | blt 1232, console 6664 (`CE_LOG_LINES` 32; rusEFI 64), conn 2064 | 9960 | measured |
  | output channels growth to rusEFI's 2252 + tx buffer | 2048 | estimate |
  | derived caches of all the libraries | 3000 | estimate |
  | stack reserve `ce_stack_min` | 12288 | measured + design |
  | `ce_ram_margin`, never allocated | 4096 | design |
  | Lua heap, region 0 (what is left) | about 50200 | |

  The Lua heap is the two leftovers added: **57000 bytes** against `CE_LUA_HEAP_MIN` 55296 (the
  measured need of an 8270-byte dense script; an 8000-byte one needs about 54.1 KB). Off on the
  F405, as in rusEFI: the knock spectrogram, the perf trace, the histograms (11176 + 3616) and
  `ce_net`.

  Step 1 of the RAM plan (one copy of the tune) took the SRAM `end` from 49864 to 37048 and the
  CCM from 36808 to 22004. **Step 3 (platform memory)**: `eng` moved to the CCM, the trigger-check
  scratch (`chk_s`, `chk_d`, 3552) left `ce_trigrf.c` for the big buffer, page 3 left the CCM (8192
  in the CCM before), and the stack reserve is now 12288: `end` is **20564** (SRAM) and `.ccm`
  **34952** (`./build.sh fw`).

  **Step 4 (sensors)**: the sensor channels are restart fields (32 names; 80 restart fields in all),
  so the hold holds **64 ranges** instead of the plan's 32 (`CE_HOLD_RANGES`, +256 bytes of CCM,
  `ce_tune` 1572): a TunerStudio write of the whole sensor block, or a page of the 80, could not be
  held with 32. The area's floats are `F32` with rusEFI's limits (thermistor points, resistances,
  linear sensor and wideband calibration, MAP/baro pressure, pedal and wastegate volts, the
  smoothing alphas, `driveWheelRevPerKm`); a limit whose lower end is above 0 in rusEFI
  (`driveWheelRevPerKm` 100) starts at 0 here so that a page 2 stored before the area existed
  (zeros) still decodes. Scaled integers stay where rusEFI has them (`tps_limit_t`, `etbSplit`,
  `vssGearRatio`, the idle position, the fuel level bins). `.ccm` 35416, `end` 20620, `sens_rt` 8132,
  `cfg` 4572 (`./build.sh fw`); Lua heap with every branch merged: SRAM 50136 + CCM 6536 = 56672
  against the least allowed 55296. `ce_p2_sens_configure` restarts the library only when its
  derived settings changed (a hash), or after `restart_engine`, as rusEFI reconfigures sensors on a
  burn, not on an online map edit.

  **Step 4b (sensor leftovers: MAP averaging, gear detector, CDM ion sense)**: the area gets 17
  fields at 4992 - 5158 (**166 declared bytes**; the area's 1024 stay): `isMapAveragingEnabled`,
  `measureMapOnlyInOneCylinder`, `mapMinBufferLength` (U32, rusEFI's `int`; 0 allowed so that a page 2
  stored before has zeros that decode, the library reads it as 1), `mapExpAverageAlpha`, the four
  `map_sampling*` F32[8] tables, `totalGearsCount`, `gearRatio` U16[10] x 0.01, `finalGearRatio`
  U16 x 0.01, the four gear/slip source and enable switches, `transmissionSlipMinVss` and
  `clutchDownPin` (cefi's: 0 none, 1 the board's clutch switch; rusEFI's pin is a board input
  here, and the gear detector asks only "assigned"). The libraries read all of it in place (R2):
  `ce_mapavg_update` interpolates the F32 tables with `ce_curve_f32_f32`, `ce_gear` reads
  `gearRatio` and `finalGearRatio` as `raw * 0.01f`, as rusEFI's `scaled_channel`. The only derived
  state is what the interrupts need (`ce_mapavg_configure`: enabled, one cylinder, cylinder count,
  filter alpha, the minimum buffer length; `ce_gear_configure`: the thresholds between gears), rebuilt
  with `ce_p2_sens_configure` when the tune's `ok_ver` moved; the window starts of `ce_mapavg_update`
  (every 5 ms) become the interrupts' with `ce_mapavg_publish` inside `ce_engine_publish`. The
  MAP averaging windows are scheduled from the trigger tooth like the knock windows: output
  `CE_OUT_MAPW(k)` (not a pin, `CE_NOUT` 37 to 49), the queue's on is the window start and off its end
  (`ce_p2_sens_mapw`), and the fast ADC is the end of each ADC1 DMA scan (about 13 kHz,
  `DMA2_Stream0`, same priority as the trigger and timer interrupts, switched on by the main loop only
  while averaging runs; `ce_p2_sens_map_adc`). Output channels grow to **336 - 407 (72)**
  (`isMapAveraging`, `isMapValid`, `instantMAPValue`, `mapPerCylinder1..12`, `detectedGear`,
  `transmissionSlipValid`, `transmissionSlipPercent`, `gearboxRatio`, and two warning counters);
  the 24 bytes come from the head of Fuel 2's reserve (now 408 - 447), which has no channel yet:
  **the channel block re-plan of the plan (accel, act, tcu, trigio, and these) still has to land**.
  `./build.sh fw`: `.ccm` 36080, `end` 20636, `sens_rt` 8576, `cfg` 4740; Lua heap with every branch
  merged: SRAM 50128 + CCM 6040 = 56168 against the least allowed 55296 (+872; step 4 had +1376).
  At the planned `CE_CFG_RAM_MAX` 19456 this row's +496 turns the plan's +332 into about -170: a
  lever (docs of the plan, L0 - L7) is needed before that cap is raised.

  - **The big buffer** (`ce_bigbuf.h`): one 8192-byte block lent to one user at a time, as rusEFI's
    `BigBuffer`. `ce_cfg_check` borrows it (`CE_BB_TRIGCHECK`) for the milliseconds the trigger
    shape takes to build, and only when the arguments changed since the last check (the answer is
    kept, a few ints); `restart_engine` takes it first and stops a tooth log or scope that holds
    it; the first TunerStudio write to page 3 takes it as `CE_BB_LUA_EDIT` and keeps it until that
    page is burned. While the script editor holds it the trigger shape of a new setting cannot be
    checked: the last two checked argument sets are remembered (the running one stays in), a quiet
    check of anything else answers "busy" and is retried every 2 ms without counting as a pass
    (`ok_ver` moves only for a real change), and a restart edit waits, retried every 2 ms, until
    the buffer is free. A burn of page 1 or 2 stores the script first, so the buffer is free for
    its check (TunerStudio burns 1, 2, 3 in that order); a year preset answers busy until the
    script is burned (a reboot discards it). The tooth log and scope answer
    busy the other way round.
  - **Page 3 on the F405** (`ce_page3.c`) is read from its flash record (a `ce_store2_index`
    built at boot and after every save: a chunk read is a copy, not a walk of the store; zero past
    its end),
    edited in the big buffer, burned from it (`ce_store2_save` with the buffer as the source), and
    the buffer released. The Lua port will read the mapped record in place (`ce_lua_start_reader`).
  - **The Lua heap and the stack** (`stm32f405vg.ld`): region 0 is `__lua_ram_base` (after `end`)
    to `__lua_ram_end`, region 1 is `__lua_ccm_base` (after `.ccm`) to `__lua_ccm_end`. The linker
    `ASSERT`s that they add up to `ce_lua_heap_min` (0 until the Lua port is linked; the budget
    link sets 55296) and that the stack reserve and the margin fit. The stack reserve is 12288
    (Lua's worst C stack at `LUAI_MAXCCALLS` 32 is 8380 B, the main loop about 1.5 KB, interrupts
    about 1.2 KB, about 1 KB spare). An MPU no-access region of 32 bytes at `__lua_ram_end` (the
    bottom of the margin, `hw_mpu_guard`) turns a stack overrun into a fault. It is a lock-up, not a clean
    reset: MemManage is not enabled, the HardFault entry stacks into the same region, so
    `Default_Handler` (outputs off) does not run and the watchdog (about 250 ms) resets the chip.
    A handler stack apart from the main loop's (PSP, MEMFAULTENA) would fix that; not done yet.
  - It is checked at link time: `./build.sh fw` links every firmware a second time with a
    stand-in object (`build/fw/<board>/budget/standin.c`) holding the measured RAM of **each
    unmerged branch** (`sa_<branch>`, one line per branch, the table above) and `cfg` grown to
    `CE_CFG_RAM_MAX` (`sa_cfg_growth`, in the CCM), and `--defsym=ce_lua_heap_min=55296`; it
    fails if that does not fit and prints what is left for Lua. **When a branch merges, its real
    objects replace its stand-in: delete that branch's line in `build.sh`, and not before, even
    with the Lua port linked.**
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
  U32 F32`; 16- and 32-bit fields are aligned. A non-empty option list makes the field a list.
  A table's values are stored row by row. Field names are unique over both pages.
- **Types follow rusEFI.** A setting rusEFI stores as `float` (PID gains, sensor coefficients,
  Lua settings, the float tables) is `F32`: IEEE-754 binary32, little-endian on the wire, a
  `float` member of `ce_cfg`, `scale` `"1"`, limits as decimals (`"-1000"`, `"0.0001"`), and the
  `.ini` line `scalar, F32, offset, units, 1, 0, lo, hi, digits` exactly as rusEFI writes it.
  What rusEFI stores as an integer or `scaled_channel` stays a scaled integer (`U08 S08 U16 S16
  U32`) with rusEFI's scale: `scale` is the real value of one count (`"0.01"`, `"0.1"`) and the
  engine reads `CE_F_<name>(c)`, `(float)c->name * scale`, listed in the area's
  `CE_P2_<AREA>_F(X)` as `X(name, factor)` (a test compares each factor with the scale string).
  An `F32` is read as `c->name`, with no decode: the conversion to and from the stored bits
  (`ce_f32_from_bits`, `ce_f32_to_bits`, `ce_dec_f` for the limits) is portable C built from
  multiplications by powers of two, runs only in the codec, `msq2cefi` and `ce_tune_set`, and
  refuses NaN and Inf (a page that carries one is a refused page: it reads as the largest float,
  which no limit allows). Every element, an `F32` included, is always within `lo`..`hi`.
- **Reading a table in place.** `ce_tab.h` interpolates a member array without copying it to
  float, as rusEFI's `interpolate2d` and `interpolate3d` do: `ce_curve_<bins>_<values>` and
  `ce_tab2_<z>_<x>_<y>` for every combination of `s08 u08 s16 u16 f32`, with the value scale (units per
  count) and the bin multiplier (counts per unit: the exact `float(TMult)/TDiv` constant, not `1/scale`) as arguments; the
  input is scaled once and compared with the raw bins, bit-identical to rusEFI's `interpolate2d`/`interpolate3d`
  (`getBin`). Not to rusEFI's `Map3D` (`table_helper.h`: boost, vvt, gppwm, Lua tables, traction control), which
  interpolates raw counts and multiplies by `1/ratio` once; a Map3D-style variant is due before Step 5 and Step 7. They are total for any bins (non-ascending bins give the lower cell, NaN gives
  the first cell), because the tune guarantees only each element's own range.
- **Generated constants.** `ce_cfg_gen.h` (`./build.sh ini`, from `tools/mkini -h`; committed, and
  `./build.sh test` fails if it is stale) has `CE_N_<f>`, `CE_ROWS_<f>`, `CE_COLS_<f>`,
  `CE_LO_<f>`, `CE_HI_<f>` (raw counts, float literals for `F32`) and `CE_RESTART_<f>` for every
  field, so the core can check a bound at compile time (`P_STATIC_ASSERT(CE_HI_cylinders <=
  CE_MAXCYL, ...)`).
- **Budgets.** Only declared fields cost RAM. Each area has a `CE_P2_<AREA>_BUDGET` (declared
  bytes, in `ce_p2_area.budget`); the area's fields must stay within it, and page 1's declared
  bytes plus every budget must stay within `CE_CFG_RAM_MAX` (a test checks both). Raising a
  budget means updating the RAM table in the same commit.
- **Restart fields** are listed in `CE_CFG_RESTART` / `CE_P2_<AREA>_RESTART` and applied only with
  the engine stopped; `tools/restart_lint.sh` (run by `./build.sh test`) fails if the core
  assigns one outside the tune's own files. Tests build a tune with `ce_cfg_defaults` and
  `ce_test_setf(c, "name", v)`, which fails the test on a value that is out of range or not
  exact at the field's scale.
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
| Sensors | `ce_p2_sens` | 4352 - 5375 | 1024 | 336 - 407 | 72 |
| Fuel 2 (LTFT, blends, second tables, injection timing) | `ce_p2_fuel2` | 5376 - 6911 | 1536 | 408 - 447 | 40 |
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

The Sensors area uses page-2 bytes 4352 - 5158 (207 fields, 4352 - 4991 the sensor layer and 4992 - 5158 MAP averaging and the gear detector; the rest of its 1024 is free) and output channels 336 - 406. Its fields carry rusEFI's names (`clt_tempC_1`, `oilPressure_v1`, `tpsMax`, ...), scaled integers where rusEFI has floats; `sens_en` (offset 4352) switches the whole layer on, `sens_use_*` let it replace the engine's own readings.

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

A platform gives the core: `board_ram.h` (`CE_RAM_CPU`, `CE_RAM_DMA`), the page hooks of `ce_ts`
(`page_read`, `page_write`, `burn`) over `ce_tune`, a `hw_tune_map` / `hw_tune_save` pair over
`ce_store2_*` (two sectors, or the one sector's `ce_store_save` where the flash has only one that
can be spared), the big buffer's placement, and a linker script with the heap regions and
`ce_stack_min`. The F7, H7 and AT32 have far more RAM: page 3 is resident there (`static char
page3[CE_PAGE3_SIZE]`, rusEFI's per-board size), `CE_CFG_RAM_MAX` is 24576, `ce_stack_min` 16384,
the console has 64 lines, and the Lua heap is the leftover (over 300 KB on the F767 and H743; the
H7's records are padded to 32 bytes for its 256-bit flash words). Their CPU RAM is the DTCM and
their DMA RAM a non-cacheable SRAM (MPU), as in rusEFI.

## Storage and the protocol, briefly

- Flash (`src/core/ce_store.c`, used by `hw_tune_save` / `hw_tune_map`): each burn appends one
  CRC-checked record for one page; the newest valid record of each page wins; a damaged or torn
  record falls back to the older one of the same page. A page-2 or page-3 record may be shorter
  than its page (`ce_store_trim`: trailing zero words are not stored; they read back as zero),
  and page 3 has no layout number or check: any stored script loads. A tune stored before page
  2 existed is a page 1 record: it loads, and page 2 starts from the factory values; no page-3
  record is an empty script. A damaged or other-layout
  page 2 is replaced by the factory page 2 and never costs page 1 (`ce_tune_load`).
- Storing: a burn appends one record to the active sector, programmed from a `ce_store_src` (the
  tune encoded a 256-byte chunk at a time, or page 3 from the big buffer; two passes, CRC then
  words, magic last; only the page being burned is asked for). When the sector is full the
  other one is erased and the newest record of each other page is copied into it from flash
  (above); if the pages cannot all fit, the save is refused before anything is erased. The walk of
  the log steps over every record with a valid magic by its length, so a damaged older record cannot
  hide the newer ones. `ts_burn` refuses (busy) when `ce_tune_burn_check` says no (a value out of
  range or a restart field is still held, or the tune fails `ce_cfg_check`), so a full sector never
  burns a known-bad tune. Page 1 is read only from a record of exactly 4096 bytes (an older
  firmware's shorter CEFI record is ignored); a shorter page-2 record is zero-filled.
- Downgrade: older firmware reads sector 11 only, and walks it at a fixed 4108-byte stride. Once a `CEF2` record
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
- Year presets: the TunerStudio year button (`ce_cfg_preset`, in place, engine stopped, then the engine core restarts; page 3, the script, is not part of a preset and is left as it is). Whenever
  page 2 is not the stored one (no page-2 record, or it was refused), it is the factory page 2
  built like page 1's: the board hook, the year preset, then the board hook again (a preset restarts page 2 from its defaults) (the refused page 1's `year_preset`, or
  the accepted page 1's) applied. `ce_tune_load` builds the factory tune in `cfg`, then decodes the stored page 1 over it
  from its mapped record (so page 1 is the stored one and page 2 the factory's), with no scratch copy. A port may therefore set
  board- and year-specific page-2 values in the board hook and `ce_cfg_preset`.
- TunerStudio (`ce_ts.c`): `R`, `C`, `B`, `k` take the page identifier in their first argument:
  the two bytes of the `.ini`'s `pageIdentifier` as sent, read little-endian as rusEFI does.
  `"\x00\x00"` is 0x0000 (page 1), `"\x00\x01"` is 0x0100 (page 2, `CE_TS_PAGE_ID(1)`) and
  `"\x00\x02"` is 0x0200 (page 3, the Lua script). Offsets restart in each page; any other id
  answers "out of range". The `.ini` declares `nPages = 3`, per-page sizes, the identifiers and the per-page commands. TunerStudio burns each
  page it changed with its own `B`. `R` and `C` go through the `page_read` / `page_write` hooks
  (the tune is not in RAM as bytes); `k` (CRC of a range) is worked on 256 bytes per `ce_ts_tick`
  and answered when done, so a 20 KB page takes about 80 ms and no main-loop pass is long.
  Bytes of a page that no field covers are not kept: they read back as zero (rusEFI keeps them). `tests/tools/tsid_check.c` (run by `msq2cefi_test.sh`) reads
  the identifiers from `ini/cefi.ini` and drives R, C, k and B with them on all three pages.
  Page 3 changes do not touch `ce_cfg` (the Lua port reads the text from the flash record, or from the big buffer once edited).
- Adding page 4 later: `CE_STORE_NPAGES`, `CE_TS_NPAGES`, `CE_NPAGES`, a new magic, the `.ini`
  `nPages` lists and one `ce_cfg_page_size` case; `ce_store_save` and `ce_ts` are generic.

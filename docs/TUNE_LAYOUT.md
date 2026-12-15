# The tune layout: the pages

The tune is the pages below. Pages 1, 2 and 4 are fields of the one `ce_cfg` struct the engine
code reads (`cfg->rev_limit` and `cfg->knock_x` look alike). Page 3 is the Lua script text,
plain bytes that are not in `ce_cfg` (rusEFI also keeps `luaScript` on a TunerStudio page of its
own, `page5_s`, so it does not eat the main page's budget). Page 4 is rusEFI's `page4_s`, the second
tables. The TunerStudio page identifiers are rusEFI's; see "Step 4d" below.

| | Page 1 | Page 2 | Page 3 | Page 4 |
|---|---|---|---|---|
| Holds | the original tune | every new setting and table (28 areas) | the Lua script text (zero-terminated; rusEFI allows 8000 bytes by default, boards up to 48000) | the second VE and ignition tables, the torque table (rusEFI `page4_s`) |
| Declared in | `src/core/ce_cfg.h` (`CE_CFG_SCALARS`, `CE_CFG_ARRAYS`) | `src/core/ce_p2_<area>.h`, joined by `src/core/ce_cfg2.h` | no fields: one string, `luaScript` of `CE_PAGE3_SIZE - 1` = 8191 bytes (`@LUASIZE@` in `cefi.ini.in`) | `src/core/ce_p4_second.h` |
| Size | 4096 bytes (`CE_PAGE_SIZE`), **full** | 26624 bytes (`CE_PAGE2_SIZE`) | 8192 bytes (`CE_PAGE3_SIZE`) | 1268 bytes (`CE_P4_SIZE`), record 1272 |
| Layout number | `CE_CFG_LAYOUT`, field `tune_layout` at 4092 | `CE_CFG2_LAYOUT`, field `tune2_layout` at 8190 | none (text) | `CE_P4_LAYOUT`, `tune4_layout` at 1268 of the record |
| Revision stamp | `tune1_rev` at 4088 | `tune2_rev` at 8188 | none | `tune4_rev` at 1270 of the record |
| In RAM | `ce_cfg` members only (CCM): the one decoded copy | the same copy | **not resident on the F405**: read from its flash record, edited in the big buffer (`CE_BB_LUA_EDIT`); resident on the F7, H7 and AT32 (`CE_PAGE3_SIZE` per board) | the same copy |
| TunerStudio | `page = 1` (wire id `00 00` = 0x0000) | `page = 5` (`00 05` = 0x0500) | `page = 4` (`00 04` = 0x0400) | `page = 3` (`00 03` = 0x0300) |
| Flash record | magic `CEFI`, 4096 bytes | magic `CEF2`, trailing zeros trimmed | magic `CEF3`, trailing zeros trimmed | magic `CEF4`, 1272 bytes whole |
| msq2cefi | the `.msq` page 0 | the `.msq` page 4 | the `.msq` page 3: constant `luaScript` | the `.msq` page 2 |

Page 1's offsets never change (stored tunes and `msq2cefi` depend on them). **New fields go on
page 2.** The ranges that existed before page 2 grew (0 - 8191) never move either.

## Step 4d: pages, revisions, BIT fields (RAM_PLAN amendment A)

**The page table.** TunerStudio's page identifiers are rusEFI's (`tunerstudio.h TS_PAGE_*`); cefi's
second settings page takes 0x0500, which rusEFI does not use. The firmware's pages are one table,
`ce_page_table` in `ce_pagetab.c`, read by `ce_ts` (the sizes it answers with), by mkini (the `.ini`'s
`nPages`, `pageSize`, `pageIdentifier`, the commands, and the ordinal of each `page = N`) and by
`msq2cefi` (the `<page number>` of a `.msq` is the 0-based position in the `.ini`'s page list). A page
that has no size is not in the `.ini` (rusEFI's TSProjectConsumer rule).

| wire id | ini page | internal index | content | TS size | flash record | in ce_cfg |
|---:|---:|---:|---|---:|---|---|
| 0x0000 | 1 | `CE_PG_SET1` 0 | settings page 1 (offsets frozen) | 4096 | `CEFI` 4108 | yes |
| 0x0100 | 2 | `CE_PG_SCATTER` 5 | tooth log scatter offsets (`highSpeedOffsets` U16[128], noMsqSave) | 256 | none | no: held by `ce_ts` (step 6) |
| 0x0200 | 3 | `CE_PG_LTFT` 4 | the long-term trims `ltft_table_bank1/2` (F32 16x16 each, noMsqSave, no burn command) | 2048 | `CEF5` 2060, stored by the firmware when the engine stops | no: the platform's `ce_ltft_state` (step 8) |
| 0x0300 | 4 | `CE_PG_SECOND` 3 | the second tables, rusEFI `page4_s` byte for byte | 1268 | `CEF4` 1284 | yes, 1272 |
| 0x0400 | 5 | `CE_PG_LUA` 2 | the Lua script text | 8192 | `CEF3` | no |
| 0x0500 | 6 | `CE_PG_SET2` 1 | settings page 2 (28 areas) | 26624 | `CEF2` up to 26636 | yes |

Page 0x0200 has its size since step 8 (the LTFT trims; the signature is `p4096+256+2048+1268+8192+26624`): the `.msq` page numbers are 0 (settings 1), 1 (scatter), 2 (LTFT), 3 (second tables), 4 (Lua), 5 (settings 2). Page 0x0100, the scatter offsets of the tslog
port (step 6), has its size: the `.msq` page numbers are 0 (settings 1), 1 (scatter, no constants), 2 (second
tables), 3 (Lua), 4 (settings 2). The internal
index is what the hooks (`page_read`, `page_write`, `burn`), `ce_tune`, `ce_tune_hold` and the store
use; `ce_ts_pg_of_id` (its own inverse) converts. The signature lists the pages' sizes in the `.ini`
order: `p4096+256+1268+8192+26624` (`p4096+1268+8192+26624` before step 6).

**Second tables (page 4).** `src/core/ce_p4_second.{h,c}`: the 19 fields of rusEFI's `page4_s` at its
offsets and with its names (`secondVeTable`, `secondVeLoadBins`, ..., `torqueTable`, `torqueRpmBins`,
`torqueLoadBins`), checked against rusEFI's `.ini` by `tests/ini_test.sh` (the fixture
`tests/fixtures/rusefi_page4.ini`). The flash record is 1272 bytes: the page and two stamps,
`tune4_layout` (1268) and `tune4_rev` (1270), which are not on the TunerStudio page and not in the
`.ini`. The defaults are rusEFI's `secondTablesSetDefaults`: the primary tables and axes copied (the
load axes from 0.1 kPa to 1 kPa, rounded), linear blend curves 0..100, the torque table zero. The torque
axes keep `setRpmTableBin` and 0..100 (PARITY D7). Page 4 is judged after pages 1 and 2 and on its own: a
valid `CEF4` survives a refused page 1 or page 2; with none, or a refused one, it is copied from the
page 1 that is in RAM then. `secondVeTableInput` and `secondIgnitionTableInput` are restart fields (a pin
number as a plain number: rusEFI lists the pin names).

**Blends.** Area `blend` (20480, 2816 bytes): rusEFI's 14 `blend_table_s` (188 bytes each, 8x8 table,
the load and rpm axes, the parameter and y-axis override, the blend bins and values) in rusEFI's order
(`ignBlends1-4`, `veBlends1-4`, `boostOpenLoopBlends1-2`, `boostClosedLoopBlends1-2`,
`targetAfrBlends1-2`), each member at its `blend_table_s` offset (`tests/fixtures/rusefi_blend_table_s.txt`).
Defaults are rusEFI's. `accel`, `act`, `tcu`, `trigio` and `spare2` are empty areas with their budgets;
`boost2` has none (its blends moved to `blend`).

**BIT fields.** A boolean of page 2 or 4 is a `BIT` (rusEFI's bit members), listed in
`CE_P2_<AREA>_BITS(X)` as `X(name, byte, bit, "off label", "on label", since)`. Its value is one bit
of `ce_cfg.cbits` (`CE_B(c, name)`, set with `CE_SETB`; the enum `CE_BI_<name>` is made from the lists,
not generated), the page byte and bit are in the field table (`offset` is the byte: no bit address is
ever kept, it would not fit a 16-bit `int`). The codec reads and writes the bit and keeps its
neighbours; TunerStudio writes a byte and every BIT in it takes its bit. The `.ini` line is
`bits, U08, <byte>, [<bit>:<bit>], "off", "on"`. Page 1 keeps its U08 booleans (its offsets are
frozen). Lints in `tests/test_gen.c`: no page-2 or page-4 U08 with two options (L-BIT1), a byte that holds a
restart bit holds nothing else (L-BIT2: `ce_tune` holds a restart BIT as its byte, held while the engine
runs and applied by the tick like any restart field; step 6: `camSimulatorPinMode`, listed in
`CE_P2_<AREA>_RESTART_BITS`). The 25 two-option U08 of the sensors area are
BITs at (their byte, bit 0).

**Alignment-ordered members.** `ce_cfg` members are emitted 4-byte types first, then 2-byte, then
bytes (token-pasted per-type macros over the same lists), so nothing is lost to padding; the wire
offsets are in the field table and the codec uses `offsetof`. `CE_CFG_PAD_ALLOW` (16) bounds
`sizeof(ce_cfg)` minus the declared bytes (a test).

**The budget rule** (replaces the plain sum): page 1 declared + the 28 area budgets + page 4 declared +
`CE_CFG_PAD_ALLOW` <= `CE_CFG_RAM_MAX`. At 4d: 3901 + 14264 + 1272 + 16 = 19453 against 19456 on the
F405/F407 (the cap moved from 18432; the other MCUs stay at 24576), and the `build.sh` link grows `cfg` to the cap.

**Tune revisions.** `CE_TUNE_REV` (ce_cfg.h) is one counter for every stored page. Each page record
carries the revision it was written with in a read-only field (`tune1_rev` at 4088, `tune2_rev` at 8188,
`tune4_rev` at 1270 of the record); a burn writes `CE_TUNE_REV`, TunerStudio and `ce_tune_set` cannot
change them, `mkini` does not list them and no `.msq` carries one. A field is tagged with the revision
that added it, in the area's `CE_P2_<AREA>_SINCE(X)` list (`X(name, rev)`; `CE_CFG_SINCE`, `CE_P4_SINCE`;
a BIT carries its own). `ce_tune_load` decodes a stored page only for the fields whose revision is not
above the stored one; the others keep their factory default, **not 0**: so a field added inside an
existing area never loads as zero (this replaces "a field added in free space reads 0"). **Revision 0
is the rusefi-port field set** (`tests/tune_fields_rev0.txt`); every sensor field, the blends, page 4 and the
stamps are revision 1. `tests/tune_fields_rev<N>.txt` is the field set at revision N (a field not in
the previous snapshot must carry its revision; `tests/tune_fields_retired.txt` lists the removed ones),
checked by `tests/ini_test.sh`. A merge that adds or changes fields adds 1 to `CE_TUNE_REV`, tags them,
adds a migrate hook for a changed range or meaning, stays inside the area budget and adds the new
booleans as BITs.

Rules that follow: a field added after revision 0 may use only bytes no earlier layout assigned to
another field (never retired page-1 bytes, never 8064 - 8091 where `demo_*` lived: an older firmware reads
them as the old fields); a stored revision newer than the firmware loads (the fields it knows are decoded
under this firmware's meaning, the others skipped; a migrate hook that changed a range or meaning is a
downgrade hazard, listed here per revision: none yet); a page refused by its checks resets only itself.

Upgrade and downgrade (tested in `tests/test_p4.c`, `tests/test_rev.c`, `tests/test_store2.c`):

| stored | result |
|---|---|
| main (CEFI only) | page 1 loads; settings 2 and page 4 get factory defaults |
| rusefi-port (CEF2 8204 bytes, the `demo_*` bytes, no revision) | revision 0: every field that is revision 1 (all sensor fields, the blends, the stamps) gets its default, no zero (bias resistor 0 ohm, `vssFilterReciprocal` 0); the demo bytes are ignored |
| port-integ development, steps 4 - 4c (CEF2 with sensor fields, no revision) | indistinguishable from rusefi-port by revision, so its sensor fields are defaults too. Accepted (not a released format): re-enter or re-import the `.msq` |
| no `CEF4` / no `CEF5` | page 4 copied from page 1 / zero trims |
| downgrade to before 4d | that firmware refuses a `CEF2` longer than 20480 and uses the factory settings 2; its compaction drops `CEF4`. Erase the tune sectors or re-burn before going back |
| downgrade between post-4d revisions | unknown fields skipped, known ones decoded under the older meaning: safe for appended fields; the meaning changes of a revision are listed above |

**Storage.** The magic family is `CEFI` (id 0) and `CEF2` .. `CEF9` (ids 1 .. 8): settings 2, Lua, second
tables (`CEF4`), LTFT (`CEF5`, not here yet). `CE_STORE_NPAGES` is 5, `CE_STORE_NIDS` 9. A record of an id this
firmware does not know (5 .. 8, CEF6 .. CEF9) is checked, stepped over and **carried through a compaction** by
`ce_store2_save` (never offered to a reader, never in `ce_store2_index`), so a later page survives a
downgrade to a firmware that has this rule. (`ce_store_save`, the one-sector writer, cannot: its
sector is erased before the pages are rewritten from the caller.) Worst newest set on the F405: 4108 +
26636 + 8204 + 1284 + 2060 (LTFT) = 42292 of 131068 usable per sector.

**Bench check A5** (to do on the bench, not by a test): open a cefi `.msq` saved before 4d in TunerStudio
with the new `.ini` and confirm that every settings-1, settings-2 and Lua value is restored. TunerStudio
matches `.msq` constants by name, not by page ordinal or identifier; if it does not, keep the firmware
identifiers and have mkini list settings 2 as `.ini` page 2 (an `.ini`-only change) and run old `.msq` files through
`msq2cefi`.

## Why these sizes

The port branches (electronic throttle, CAN, CAN dashes, smart driver chips, Lua, boards and
presets, GDI, VVT per cam, more ignition, idle and boost tables) need roughly 12 KB of tune
space beyond the first plan. rusEFI's own sizes, for scale: ETB about 1.5 KB, Lua tables and
curves about 2 KB, the Lua script 8000 bytes.

- **Page 2 is 26624 bytes** (`CE_PAGE2_SIZE`): the old 8192 plus 12288 for the first new areas and 6144
  for blend, accel, act, tcu, trigio and a reserve (step 4d; table below). A reserved range costs only the TunerStudio page buffer, not `ce_cfg` members:
  `ce_cfg` holds only the fields that are declared, so an area that is not written yet costs 0
  bytes in the one decoded copy (`cfg`).
- **Page 3 is the Lua script, 8192 bytes** (`CE_PAGE3_SIZE`), not a field of `ce_cfg`: 8000 bytes
  of text in `ce_cfg` would waste 8 KB, and the Lua port wants the text
  as one string in one place anyway. On the F405 it is **not resident**: it is read from its flash record and edited in the big
  buffer (`ts_page_write` in `main.c`); a platform with the RAM (`CE_PAGE3_RESIDENT` in its `board_ram.h`: the F7) keeps
  a plain byte buffer (`page3` in `main.c`, `ce_p3_resident`), so a write never waits for the big buffer, and a board there has rusEFI's `LUA_SCRIPT_SIZE` for it (`BOARD_LUA_SIZE` in
  `board.h`, up to 49000): `build.sh` passes it as `CE_PAGE3_SIZE` to every unit of the firmware, the signature carries it, and the board's own `.ini`
  (`build/fw/<board>/cefi.ini`, `mkini -l <size>`) and `msq2cefi` (built with `BOARD=`) have it too. The `.ini` string is `CE_PAGE3_SIZE - 1` bytes, so TunerStudio never writes the last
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
  is a 2 KB record, not 8 KB) and page 2 costs up to its last used byte. Without the blends `tune2_layout` at
  byte 8190 makes page 2 8204 bytes; the blend defaults (non-zero up to about byte 22000) make it about 22 KB today, and up to 26636 with every area written. A burn writes one
  page only, so tuning a page-1 table is about 30 burns per sector. When the active sector is full
  the **other sector is erased** (1-2 s with the CPU stalled, engine stopped), the newest valid
  record of every other page is **copied from flash to flash**, the new record is appended, and
  last the spare's sequence word (generation + 1) is programmed: that is the commit. A power cut at
  any word leaves the old sector as the tune, whole (`tests/test_store2.c` cuts at every word of
  a compaction). Nothing of a page is kept in RAM for this, so a page that lives only in flash (the
  script on the F405) survives, and an edit that was not burned is not burned along with another
  page (the old single-sector log rewrote the other pages from the caller's RAM copies). Worst
  case 4108 + 26636 + 8204 + 1284 (the second tables) + 2060 (LTFT, later) = 42.3 KB of 131068 per sector (3 full settings-2 burns between compactions). A log written by the first firmware
  (sector 11 only, records from offset 0, no sequence word) is read as generation 0 and is
  upgraded by the first compaction (into sector 10); the downgrade note below applies.
- RAM (STM32F405: 128 KB SRAM = 131072 + 64 KB CCM = 65536). **The tune exists once**: `cfg`, the
  decoded `ce_cfg`, is the only copy of pages 1 and 2 (there is no `cand`, no page-1 buffer and
  no page-2 buffer). TunerStudio's pages and the flash records are encoded from it on the way and
  edits are decoded into it as they come (`ce_tune.c`, see the header for the rules: every element
  stays within its limits, restart fields change only with the engine stopped, interrupts never
  read the tune). **A field costs its declared bytes once**; the reserved ranges of the 20 KB page
  cost nothing. Each area has a budget (`CE_P2_<AREA>_BUDGET`), and page 1's declared bytes plus
  the budgets must fit `CE_CFG_RAM_MAX` (19456 on the F405 and F407 since step 4d, `ce_cfg2.h`; rusEFI's
  `persistent_config` is 17680): a test checks it, and the budget link below grows `cfg` to it.
  Placement is `src/plat/stm32f4/board_ram.h`: `CE_RAM_CPU` is the CCM (CPU only: **no DMA can
  reach it, interrupts may use it**; `.ccm` is NOLOAD, so `main()` initialises what lives there),
  `CE_RAM_DMA` is the SRAM. Nothing in a `CE_RAM_CPU` object is ever a DMA source or target.
  **The table is the budget link** (`./build.sh fw`, `build/fw/<board>/budget/budget.map`) of the tree after step 10c with the
  levers below: the linked firmware, a stand-in for what is not instanced yet, the tune at its cap. *real* is an object of the
  firmware, *object* a library's own state type that no platform instances yet (so each link measures it as it is now; the platform code that will drive it is not counted).
  Since step 10c no step is a stand-in of its own branch any more. miata-ecus; proteus-f4 is the same but for its UART and Bluetooth rows.

  **CCM, 65536 (CPU only)**

  | Item | Bytes | |
  |---|---:|---|
  | `cfg`, the one tune, 18312 today (18300 before step 10c, 18256 before step 10b, 18128 before step 10a), grown to the cap `CE_CFG_RAM_MAX` (`sa_cfg_growth` 1144) | 19456 | cap |
  | `tune` (`ce_tune`: the 768-byte hold, 96 ranges since step 10a, counters) | 1572 | real |
  | `eng` (`ce_engine`; 18720 of it the rusEFI trigger `ce_trigrf`; 28984 before lever 1, 24504 before step 10b, 24520 before step 11c and wave D: the hwmisc channels, the spin-up and the first speed) | 24584 | real |
  | `sens_rt` (the sensor layer; 8576 before step 10a) | 8628 | real |
  | `lua` (the Lua runtime, `ce_lua_eng`) | 4672 | real |
  | `cyl_view` (the per-cylinder view) 120 (128 with the alignment before step 10c) | 120 | real |
  | Lua heap, region 1 (what is left) | 6496 | measured |
  | proteus-f4: the Bluetooth setup of step 10c (`bt1`, `ce_bt` 212, less 4 of alignment), which leaves region 1 6288 | 208 | real |

  **SRAM, 131072**

  | Item | Bytes | |
  |---|---:|---|
  | big buffer `bb` (`ce_bigbuf.c`: tooth log 2 x 4024, trigger scope, Lua edit buffer, trigger-check scratch) | 8192 | real |
  | `canio` 4548 (4128 before wave D put the CAN widebands and the AEM EGT kit in the registry), `kn_buf` (the software knock's samples) 4096, `ltft_st` 2056, `logger` 1996 (3492 before lever 2), `ts` 1088 (2804 before lever 3); since step 10b the console: `conlog` (the text log, 32 lines; rusEFI has 64) 4928, `g_err` (the fault state) 1048, `con` 808 (2080 before), `dyno` 280, the wideband update over CAN (`wbc`, `wbcc`) 88; all other statics 3808 | 24744 | real |
  | ignidle 2632 (`ce_igx` 176, `ce_bx` 316, `ce_ix` 704, four `ce_vx` 276, two `ce_vl` 32, `ce_ignidle_out` 264) | 2632 | object |
  | fuel2 and protfuel (`ce_limp` 164, `ce_launch` 40, `ce_trq` 40, `ce_nos` 36, `ce_als` 60, `ce_dfco` 32, `ce_stft` 72, `ce_lmon` 24, `ce_roll` 60, `ce_stage` 8, two `ce_inj_model` 24, twelve `ce_injev` 12) | 728 | object |
  | transient (`ce_accel` 636, `ce_fuelout` 228, `ce_pmap` 60, the views 276) | 1200 | object |
  | etb and thrmodel (`ce_etbs` 1096, `ce_etb_env` 196, `ce_thr` 32, `ce_mfi` 44) | 1368 | object |
  | actuators (`cea_rt`) | 1516 | object |
  | gdi (`ce_pt2001` 136, `ce_gdi_status` 68, `ce_hpfp` 68, `ce_gdi_out` 20, `ce_gdi_tx` 12, `ce_gdi_comms` 8, `ce_gdi_lag` 8) | 320 | object |
  | trigio (`ce_logan` 220, `ce_tadc` 156, `ce_temu` 152, `ce_tcomp` 64, `ce_tscope` 40) | 632 | object |
  | the engine sniffer (`ce_wchart`, rusEFI `WAVE_LOGGING_SIZE` 5000; a buffer of its own, as on rusEFI's F4) | 5076 | object |
  | smart chips (`ce_chips` and the SPI glue of `src/plat/stm32f4/chips.c`, real since step 10d on the boards that have them, the board's set: alphaX Silver 640, Silver rev A 440, microRusEFI 496, the legacy microRusEFI about 500, measured as the board's statics over a board without chips; none on the boards without, these two among them; before step 10d a stand-in of 856 for TLE8888 + MC33810 + TLE6240) | 0 | real |
  | the SD card (`sa_sd`), what it adds to the `logger` it replaces: `ce_sdm` 2876 (the file system 1712 of it), `ce_dtc_past` 76, the largest of the three writers 1000 (DTC freeze frame: `ce_sdw_dtc` 920 and `ce_dtcm` 80; tooth log 820; MLG 820), `ce_wbsd` 672 (616 before step 10b: it reads for `ce_wbc`), less 1996 | 2628 | object |
  | step 10a, the external devices (`ce_extdev`, merged: pin repository 1856, I2C manager 440, GPIO hub 296, SENT 212 and the chips; the plan's drv-io 3492 + drv-sens 1208). The real object, linked as `sa_xd` because no firmware instances it yet; its platform side (`ce_xd_io`, a const call table) is not written and **not counted** | 4276 | object |
  | step 10b, TunerStudio over CAN (`BOARD_TS_CAN`; rusEFI's F4 `efifeatures.h` sets `EFI_CAN_SERIAL` wherever there is CAN; off on these boards so far): its real objects as a board links them, `sa_tscan`: a `ce_ts` 1088 and a `ce_tscan` 768 (`ce_tscan_serve` feeds the protocol from the receive queue in place: the 68 of a buffer between them are gone; 3628 before lever 3; 764 before the review of 10b, which keeps whether the protocol has more of the answer it last sent) | 1856 | object |
  | step 10c, the USB drives (merged: `msc` 816, `rdisk` 300, the USB packet and the drive's flags 128; the plan 2064) | 1244 | real |
  | derived caches of all the libraries (computed values only, rule R4; their run-time state has its own rows) | 3000 | estimate |
  | alignment | 8 | measured |
  | stack reserve `ce_stack_min` | 12288 | measured + design |
  | `ce_ram_margin`, never allocated (4096 in the plan; 3840 since step 4d, L7 in part) | 3840 | design |
  | Lua heap, region 0 (what is left) | 55504 | measured |
  | proteus-f4: the TunerStudio UART of step 10c (merged: `c1`, the channel with its `ce_ts`, 1504; `dma1`, the DMA ring, 512; 8 of alignment; 3736 before lever 3), which leaves region 0 53488 | 2016 | real |

  | Lua heap, every branch merged | SRAM | CCM | Total | over `CE_LUA_HEAP_MIN` 55296 |
  |---|---:|---:|---:|---:|
  | step 9d, both boards (the link failed) | 52680 | 2280 | 54960 | -336 |
  | lever 1 in part (no `nx`), the stand-ins measured again, miata-ecus | 56216 | 4328 | 60544 | +5248 |
  | the same, proteus-f4 | 52480 | 4112 | 56592 | +1296 |
  | the SD card and TunerStudio over CAN counted too, miata-ecus | 55088 | 6568 | 61656 | +6360 |
  | the same, proteus-f4 (proteus-f4-vr, not linked yet, takes the same stand-ins) | 53072 | 6352 | 59424 | +4128 |
  | step 10a merged (`ce_extdev` real in the link, its CCM stand-in gone), miata-ecus | 55088 | 6576 | 61664 | +6368 |
  | step 10a merged (`ce_extdev` real in the link, its CCM stand-in gone), proteus-f4 | 53072 | 6360 | 59432 | +4136 |
  | step 10b merged (its stand-ins gone: the console, the text log, the fault state and the wideband update over CAN are linked; TunerStudio over CAN its real objects), miata-ecus | 55096 | 6560 | 61656 | +6360 |
  | after the review of 10b (`ce_tscan` +4), miata-ecus | 55088 | 6560 | 61648 | +6352 |
  | after the review of 10b, proteus-f4 (the same before and after the review: the 4 fit in its alignment) | 53072 | 6352 | 59424 | +4128 |
  | step 10c merged (no stand-in of it left: the USB drives, and on proteus-f4 the TunerStudio UART and the Bluetooth setup, are linked), miata-ecus | 55088 | 6568 | 61656 | +6360 |
  | step 10c merged, proteus-f4 | 53064 | 6352 | 59416 | +4120 |
  | step 10d merged (the chips stand-in gone, the real chips on the four boards that have them), miata-ecus and every Hellen and uaEFI board | 55944 | 6568 | 62512 | +7216 |
  | step 10d merged, proteus-f4 and proteus-f4-vr | 53920 | 6352 | 60272 | +4976 |
  | step 10d merged, the least of the boards with chips: alphax-silver | 55304 | 6568 | 61872 | +6576 |
  | step 11c merged (the hwmisc channels: `ce_engine` +8; the F7 and H7 steps add nothing to the F4), miata-ecus | 55928 | 6544 | 62472 | +7176 |
  | step 11c merged, proteus-f4 | 53904 | 6336 | 60240 | +4944 |
  | wave D merged (the CAN widebands and the AEM EGT kit in the registry: `canio` +420; the spin-up and the first speed in `eng`), miata-ecus | 55504 | 6496 | 62000 | +6704 |
  | wave D merged, proteus-f4 | 53488 | 6288 | 59776 | +4480 |

  55296 is the measured need of an 8270-byte dense script (an 8000-byte one needs about 54.1 KB). Off on the F405, as in rusEFI: the
  knock spectrogram, the perf trace, the histograms (11176 + 3616) and `ce_net`. Step 10d took the conservative chip set (856) away: the boards
  without smart chips, these two among them, have 856 more; the four with chips link their own set.

  Three levers, each the way rusEFI does it:

  1. **`ce_trigrf` keeps no table of phases** (`ph` and `nx`, 560 x 4 bytes each: 4480 bytes of `eng`). `ce_trigrf_phase` and `ce_trigrf_next_gap`
     work the phase of an event and the way to the next one out of the event angles at each edge, as rusEFI does at each tooth
     (`currentEngineDecodedPhase`, `findNextTriggerToothAngle`; `eventAngles` is its only table). The values are the same integers as before. The cost
     (`./build.sh bench`, both tables gone): 143 to 159 instructions a tooth, 5 to 8 %, about 1 us at 168 MHz; the set-up of a shape is 3 to 18 % shorter. The plan's form of this lever (`ph` and `nx` as `p_s16`) does not work: an event phase goes up to 71999 cdeg,
     past 16 bits.
  2. **An MLG record is written in pieces** (`ce_mlg_piece`), not from a buffer of a whole one: rusEFI's `writeSdBlock` goes field by field through 16
     bytes. `ce_log` 3492 to 1996, `ce_sdw_dtc` 4240 to 920, and neither grows with `CE_OCH_SIZE`. The channels are read when a piece is made, once a
     call, so a record the card keeps waiting goes on with newer values, as rusEFI's does; a value is never cut and the sum is of what was written.
  3. **A long TunerStudio response goes out in pieces** (`CE_TS_TXMAX` 300, was 2048; `more_step` in `ce_ts.c`): header, data, CRC, as rusEFI's
     `writeCrcPacketLarge`. The bytes on the wire are the same; `ce_ts` 2804 to 1088, for every channel there is (USB, CAN, UART), and the output channels can
     grow to rusEFI's 2252 without it (the `sa_och` estimate is gone). A buffer shared by the channels was not taken: a host that stops reading, or a slow
     link, would hold up the others.

  **Long TunerStudio responses** (over `CE_TS_BLOCK` 256 bytes of data). The pieces of one answer can be from different passes of the main loop:

  - *Tune pages*: the CRC is worked out first and the data read as it is sent, as in `writeCrcPacketLarge`. If the tune changes in between (a script, the console,
    a second channel) the CRC is wrong and the host asks again. TunerStudio reads 256 bytes at a time (`blockingFactor`), one piece, always of one moment.
  - *Output channels and the scattered read*: the CRC is of what was sent, and the channels of one answer can be a few ms apart. No value is cut in two (`och_cut`
    asks `ce_och_fields`: some channels are not aligned to their size). rusEFI sends up to 1 KB from one copy. cefi has no RAM for a copy on every channel, and a
    wrong CRC would come every time, as the channels never stand still.
  - *The tooth log*: the buffer is lent (`ce_tlog_lend`), nothing waits for it. If the log is stopped for the trigger check, the script editor or a second channel, the
    answer ends there and the host times out; it never goes on from memory that has a new owner.
  - *A host that stops reading*: after 1000 ms (`CE_TS_STALL_MS`, rusEFI's `BINARY_IO_TIMEOUT`) with the same piece in `tx` the rest is given up. A piece is at most
    263 bytes, which takes 23 ms at 115200 baud and 0.55 s at 4800, so a serial or Bluetooth link would have to be under about 2700 baud to trip it.
    Over CAN a piece is about 40 frames and waits whole behind the one on the bus: every frame sent starts the wait again (`ce_ts_alive`, called by
    `ce_tscan_serve`), so a host that asks for 127 ms between frames, the most ISO-TP allows, gets all of it (tests/test_blt.c, 19 s for 1 KB of
    channels). A host that stops sending flow control is given up by ISO-TP after 1 s, and the protocol then drops the rest of the answer
    (`ce_ts_drop`): the next request gets its own answer, not the old tail. If the protocol had already handed over the last piece, nothing is
    dropped: what it holds then is the answer to a request the host sent during the wait, and that goes out once the channel is free (rusEFI
    answers it after its BINARY_IO_TIMEOUT too). Time in which the main loop stood still (a flash erase) does not count.

  Not taken: 16 console lines (+2464, but rusEFI has 64 and cefi is at 32 already) and the sniffer on the big buffer (+5076, but rusEFI's F4 has both at
  once).

  **The stand-ins were measured again** (step 9d tree): steps 10b and 10c from the firmware each branch links (prep-p10b 391537c, prep-p10c 452683f) against
  this base's, object by object; the libraries, the SD card and `ce_extdev` (prep-p10a c3d1742) through their state types. **Not counted**: a second
  UART (2004 with its DMA ring); the DTC mode's tooth ring, which is the big buffer in cefi (rusEFI has four static buffers of its own when
  `MODULE_DTC_MANAGER` is on); and these drivers, which no platform instances:

  | Driver | Bytes | rusEFI's F4 default |
  |---|---:|---|
  | `ce_gps` | 340 | off (`EFI_UART_GPS` FALSE) |
  | `ce_hip` (HIP9011) | 172 | off (`EFI_HIP_9011` is defined nowhere) |
  | `ce_protgpio` | 140 | built in, but only the tdg-pdm8 board adds one |
  | `ce_hbridge` | 88 | off (`BOARD_HBRIDGE_GPIO_COUNT` 0; uaEFI has 1) |
  | `ce_tle9201` | 76 | off (`BOARD_TLE9201_COUNT` 0; hellen154hyundai_f7 has 1) |

  **A whole channel block on the stack** (1664 bytes, 2252 with rusEFI's channels) is kept by `ts_och` (`main.c`), `ce_lua_eng_output`, and the two record writers
  (`rec_pieces` in `ce_mlg.c`, `dtc_record` in `ce_sdw.c`). They run from the main loop one after the other, never inside the Lua parser, so they do not
  add to its 8.4 to 8.7 KB (by build; the worst the reserve has to hold). With `main`'s own frame of 560 bytes: an output channel read over TunerStudio
  about 3150 bytes (gcc's `-fcallgraph-info`, the bytes of `ts_och` 1704), a script's `getOutput` about 3160 (2596 measured by `test_memory_plan`, the same from any
  depth of script calls: a script has no `pcall` or metatable, so its calls take no C stack), a record writer about 2450 plus the file system under it. Each grows by
  588 with rusEFI's channels and stays under half of the parser's. The reserve stays 12288.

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

  **Step 4d (the tune cap 19456, the page table)**: `CE_CFG_RAM_MAX` rises from 18432 to 19456 (the 28 area
  budgets are 14264, page 1 3901, page 4 1272, padding 16: 19453); `sizeof(ce_cfg)` is 8512 today, the
  budget link grows `cfg` to the cap. The page tables add 28 bytes of SRAM (`ce_ts` page sizes 3 to 6, the store
  index 3 to 5 pages). The cap alone took the Lua heap of step 4b (SRAM 50128 + CCM 6040 = 56168) to
  SRAM 50104 + CCM 5024 = **55128**, 168 bytes below `CE_LUA_HEAP_MIN` (55296), so the link ASSERT
  failed, as the amendment said it might (its figure, 55628, was for the step-4 tree, before the 496 bytes of
  step 4b). **Lever taken: `CE_HOLD_BYTES` 1024 to 768** (+256 of CCM). The hold keeps the largest table
  (512 bytes, page 1 or page 4) and every restart field (about 170 bytes) at once; it is not the amendment's
  L1 (`CE_HOLD_RANGES` 64 to 32), which would put a whole-`.msq` load of the 82 restart fields back into the
  busy livelock of step 3. The hold's size: the largest table (512 bytes) plus the restart fields'
  137 bytes of the .msq load is 649, so 768 keeps a margin of 119 bytes over the worst whole-load.
  **Second lever: `ce_ram_margin` 4096 to 3840** (the plan's L7 in part, +256 of SRAM; the margin is
  never allocated, the stack reserve `ce_stack_min` 12288 and the MPU guard are untouched).
  Measured at step 4d (the table above is today's): **Lua heap SRAM 50360 + CCM 5280 = 55640** against the least
  allowed 55296: **+344 bytes** of headroom (the amendment's step-4d figure is +332: the plan's 332 less the
  496 of step 4b and the 28 of page tables, plus the 256 of `CE_HOLD_BYTES` and the 256 of the margin).
  The retirement ratchet (cap back to 18432 after batches R7 - R9, a separate commit) is worth +1024.
  Firmware (`./build.sh fw`): text 205248, data 8, bss 60248.
  **Step 5 (Lua)**: the Lua port is merged and linked in every firmware (no `LUA_FW` switch, no built-in
  script, no `LUA_HEAP`). The settings left the library: `ce_lua_cfg` (2612 bytes) is gone; the script
  settings, the six curves, the four tables, their names, `vinNumber`, `engineShutDownPeriod`, the two CAN
  bits and the pins are page-2 fields with rusEFI's names, storage types and limits (area `lua`
  12288 + 1664 declared bytes: `scriptSetting` F32[8], `scriptCurve1..6` and their bins F32, `scriptTable1,2` F32 8x8,
  `scriptTable3,4` U08, the 8 table bin axes S16, `luaOutputPins` and `luaDigitalInputPins` U16[8],
  `luaDigitalInputPinModes` U08[8], three name arrays U08[n][16] (units `ASCII`: the `.ini` writes them
  as strings `scriptSettingName1..8`), `engineShutDownPeriod` F32; `vinNumber` U08[17] in `misc`; `luaCanRxWorkaround` and
  `enableExtendedCanBroadcast` BITs at the end of `can`), all revision 2 (`CE_TUNE_REV` 2,
  `tests/tune_fields_rev2.txt`). The library reads them in place (`ce_tab` for the curves and tables, `CE_B` for the
  bits); a script writes the two bits through `ce_tune_set`. `ce_lua_opt` keeps the runtime's own options
  (script, time limits). Real sizes: `ce_lua_eng` 4816, 4672 after the review fix (CCM); `./build.sh fw`: text 324592, data 88, bss 66760
  (`.ccm` 36 KB), Lua heap with every branch merged **SRAM 50272 + CCM 5176 = 55448**, which was **+152** over
  `CE_LUA_HEAP_MIN` (55296) before the review fix (step 4d had +344: `lua`, the real `ce_lua_eng`, is **4816**
  bytes in the link, 100 above its 4716 stand-in, 52 of them the `ce_lua_stat` copy; newlib's `_impure_data` and
  `_impure_ptr` (80) came in through libm's errno once `-lm` was linked; and three words of statics).
  **Review fix**: `__errno` is the platform's own one int (`main.c`), so the reentrancy block is out of the link
  (+80), and the script message ring is 4 x 64 bytes instead of 4 x 100 (+144; a debugger aid, the lines are
  cut at 63 characters). Measured: **SRAM 50344 + CCM 5320 = 55664, +368** (the amendment's plan: +332), with text
  324720, data 8, bss 66624. `build.sh` now checks that no object of the core, the Lua runtime or the platform
  references libm or `__errno` (only the interpreter's own objects, the Lua math library, may). The link assert is on in every link (`ce_lua_heap_min` 55296). The heap is two regions
  (`ce_lua_region`, first fit, a block remembers its region), the script is read from its flash record in
  place (`ce_lua_start_reader`) or from the edit buffer, `LUAI_MAXCCALLS` is 32 (`luaconf.h`), and
  `tests/test_lua.c` `test_memory_plan` paints the stack on the Cortex-M4: the dense script of about 8100 bytes starts in
  55296 bytes (region 1 the link's CCM leftover, 6352 on proteus-f4 in the table above, region 0 the rest of the 55296 minimum) and the stack used stays under 10240 bytes; the script is the
  page's full 8191 bytes, and nesting depths 28 (the deepest that loads), 30 (the most stack used) and past the
  limit are all measured.
  A factory reset or a preset empties the script page (`ce_p3_defaults`, rusEFI `resetExtraPages`) without
  holding the big buffer: a page that is already empty is left alone, a stored script marks page 3 `cleared`
  (reads give zeros, `ce_p3_text` no script, a burn stores the shortest record, a write starts from zeros), so a
  second preset before a burn, the tooth log and the trigger check are not blocked. `tests/test_store2.c`
  covers it.
  New output channels 800 - 853 (`luaInvocationCounter`, `luaLastCycleDuration`, `luaMaxCycleDuration`,
  `luaMemoryUsed`, `luaGauge1..8`, `luaState`, `luaDash`, `luaCanTxDropped`, `luaCanRxDropped`), published by
  `ce_lua_eng` into `ce_engine.lua`. Still to come: `canBaudRate` and `can2BaudRate` (the CAN port),
  the shared PID (`ce_fpid`, step 7), `CE_SYS_LUA_RESET` stays 5.

  **Step 6 (tslog, trigio, twostroke, enginetests)**: tune revisions 3 - 6 (`tests/tune_fields_rev3 .. 6.txt`). New
  page-2 fields, rusEFI's names, types and limits: **log** area 23 declared bytes (`sdLoggerMode`, `sdCardLogFrequency`,
  `sdCardConditionalLogging`, `sdLogStartRpm`, `sdLogStopRpm`, `sdLogStopDelay`, `sdLogMinTps`, `sdLogMinMap`, `sdLogMinVss`,
  `sdLogTriggerPin` and its mode, `engineSnifferRpmThreshold`, then `engineChartSize`, `engineSnifferFocusOnInputs`,
  `debugMode`), **trigio** 37 (`triggerSimulatorRpm`, `triggerSimulatorPinModes[2]`, `camSimulatorPinMode` bit, the four
  `triggerComp*` bytes, `vrThreshold1/2_rpmBins/values/pin`), **boards** 14 (`triggerSimulatorPins[2]`, `camSimulatorPin`,
  `logicAnalyzerPins[4]`), **vvt** 5 (`mapCamDetectionAnglePosition`, `mapSyncThreshold`), **sys** 2 bits (`twoStroke`,
  `allow_no_sync`), **misc** 146 + 3 bits (`kickStartCranking`, `useNoiselessTriggerDecoder`, `overrideTriggerGaps`,
  `gapTrackingLengthOverride`, `primingDelay`, `triggerGapOverrideFrom/To` F32[18]); every area is inside its budget. The
  restart bits (`camSimulatorPinMode`, `twoStroke`, `allow_no_sync`, `kickStartCranking`, `useNoiselessTriggerDecoder`,
  `overrideTriggerGaps`) are the first restart BITs: a restart bit sits in a byte of its own and `ce_tune` holds that
  byte. The log options live in a 36-byte cache (`ce_logopt_configure`); the vr curves, the comparator bytes, the
  emulator speed, the sniffer, the gap override, the priming delay and the MAP cam are read from the tune in place.
  **The tooth log is the big buffer's**: `ce_tlog` holds `CE_TL_BUFS` 2 buffers of 4024 bytes in `CE_BB_TOOTH` /
  `CE_BB_COMPOSITE` while it is on (rusEFI's `CompositeBuffers`; rusEFI has 4 buffers only where the RAM allows), the
  trigger scope's 4096 two-byte records are `CE_BB_SCOPE`. New output channels 992 - 1006 (the 32 bytes the plan left
  unassigned: the other cams' VVT positions, `vvtCamCounter`, the MAP cam's counters, the `vvtChannel` and
  `triggerScopeReady` bits); the logic analyzer's `debugFloatField` / `debugIntField` channels (32 bytes) do not fit and wait
  for the channel block re-plan. The transmit buffers (TunerStudio and USB) are 2048 bytes now (a composite logger buffer is
  one reply): +1896 of SRAM, measured, so `sa_och` falls from 2048 to 152. Review fix: the USB driver no longer has a
  transmit buffer of its own: `usb_tx` sends from `ce_ts.tx` in place (`ts.txn` stays set until `usb_tx_idle()`), which
  gives the 2048 bytes back (the transmit-buffer lever; no plan lever L1-L7 was needed).
  Measured (`./build.sh fw`, miata-ecus): text 340928, data 12, bss 71624; `cfg` 10420 and `eng` 21336 (the engine
  carries the trigger emulator's self-stimulation, the MAP cam's counters, the noise filter and the kick-start state);
  Lua heap with every branch merged **SRAM 50280 + CCM 5176 = 55456, +160** over `CE_LUA_HEAP_MIN` 55296 (step 5: +368; tslog
  cost 40, trigio 80, twostroke 24, enginetests 64), then with the shared transmit buffer (review fix, `./build.sh fw`: text
  341184, data 12, bss 69588) **SRAM 52312 + CCM 5176 = 57488, +2192**, above the amendment's +332: the 2048 bytes of the USB
  buffer are back in the heap, and the och / caches estimates of steps 7 - 11 (152 + 3000) come out of that. `sa_tslog` is deleted; `sa_trigio` (592 + 5076) stays until the
  emulator, the scope, the analyzer and the sniffer are linked by the platform.
  **Step 7 (diag)**: tune revision 7 (`tests/tune_fields_rev7.txt`), 64 new page-2 fields in rusEFI's names, types, scales
  and limits, read in place by the libraries (the `ce_knock_tune`, `ce_knockc_cfg`, `ce_burst_cfg`, `ce_misfire_cfg` and
  `ce_swknock_cfg` copies, 3.5 KB of floats, are gone): **knock** area 556 declared bytes (`knockRetardAggression`,
  `knockRetardReapplyRate`, `knockFuelTrimAggression`, `knockFuelTrimReapplyRate`, `knockFuelTrim`, `knockSuppressMinTps`,
  `knockBankCyl1..12` bits, `knockNoiseRpmBins` U16[16], `knockBaseNoise` S08[16] x0.5, `knockGainLoadBins` x10,
  `knockGainRpmBins` x100, `knockGains1..12_table` S08 6x6, `maxKnockRetardTable` x0.25 with its bins, `knockDetectionWindowStart`,
  `knockFrequency`, `knockSpectrumSensitivity`, `cylinderBore` (a field the software knock needs: its band-pass comes from the bore),
  `knockSamplingDuration`, and the four software knock bits); **ign2** 321 (burst knock: `burstKnockEnabled`, `burstKnockDecayTime`,
  `burstKnockRpmBins`, `burstKnockTpsRateBins`, `burstKnockRetardTable` F32 8x8); **prot** 34 (the misfire detection's 12 fields: the
  zeros of rusEFI's defaults, which the library read as "the built-in value", are those values in the factory tune, because the limits begin
  above 0); **sys** `warningPeriod`. The libraries take `const ce_cfg *`; `ce_swknock` keeps only what the board decides (`ce_swknock_hw`:
  the ADC supply and the sample rate) and a derived cache (`ce_swknock_configure`), `ce_dtc_configure` copies `warningPeriod`.
  `ce_dsp` is the FFT, the windows and sin/cos/log10 only: its biquad is the shared `ce_biquad` (the sensors' file; `ce_biquad_lowpass`
  has rusEFI's default Q, `ce_biquad_lowpass_q` takes one, `ce_biquad_cook_steady_state`) and `ce_dsp_tanf_taylor` is `ce_tanf_taylor`.
  `ce_irpm` is port-instantrpm's (0dd7795: the arrays rotate in place, no 2.2 KB stack frame in the crank interrupt), run by
  `ce_spinup` inside `ce_trigrf_edge` (one feed) with the engine cycle of the trigger shape (`ce_tw_engine_cycle`: 360 on a two-stroke).
  **Output channels: the block is 1536 bytes now (`CE_OCH_SIZE`; signature `och1536`)**: an area may own a second range past 1024
  (`CE_P2_<AREA>_OCH2_OFF` / `_SIZE`): knock 1024 - 1087 (the 16 spectrum words), ign2 1088 - 1103 (burst knock), prot 1104 - 1135
  (misfire), sys 1136 - 1159 (warningCounter, lastErrorCode, recentErrorCode1..8); the knock controller's own channels (`m_knockLevel`,
  `m_knockCyl1..12`, `m_knockRetard`, ..., rusEFI's names) are in its 128 - 175, `instantRpm` and `instantRpmRange` in misc 496 - 499 (`rtcUnixEpochTime` 504, `internalVref` 508 and `internalMcuTemperature` 510 since step 11c; 500 - 503 are for `hp` and `torque`).
  1160 - 1535 are for steps 7 - 11 (ignidle takes part of them). `test_page2` checks the ranges never overlap. The log record has every
  channel, so it is about 1.4 KB: the log tests' cards are bigger. Firmware: the engine carries the diagnostics (`ce_engine` 28360); the
  warning store, its lamp state and the 200 Hz knock controller run in the slow tick (the controller only with `enableSoftwareKnock`);
  what is not wired: the knock sensor's ADC window and the knock input of the controller, retard and fuel trim into the ignition and
  injection, the misfire detector's tooth callback, the DTC producers and the lamp pin (the page-1 knock and the CEL logic are as
  before). `sa_diag` and `sa_diag_trig` are deleted from the budget link: **Lua heap SRAM 54296 + CCM 3152 = 57448, +2152**.
  **Step 7 (sdcard)**: tune revision 8. The SD manager's settings are `isSdCardEnabled` (a restart bit: the card is started at
  boot) and `alwaysWriteSdCard` (log area, byte 7707 and 7708, 2 bits) beside the `sdLoggerMode` that tslog declared;
  `ce_sdm_configure` copies the three into `ce_sdm.cfg` (a derived cache of three integers; `ce_sdm_cfg` is no longer a tune).
  The factory tune has the card on (rusEFI's default is off and each board turns it on). New output channels in the log area's
  480 - 484 (`sd_error`, `sdCardMode`, the `sdFlags` byte with `sd_present`, `sd_formating`, `sd_active_wr`, `sd_active_rd`,
  `canReWidebandCmdStatus`, `sd_status`), published from `ce_engine.sd` (the platform points it at `ce_sdm_out`; 0: all zero).
  The file system (`ce_fs`, a FatFs port with FAT16/32, long names, format), the writers (`ce_sdw`: `re_<n>.mlg` /
  `.teeth` / `.teethbin` with `index.txt`, the DTC and tooth writers) and the wideband update (`ce_wbsd`) are libraries: the firmware
  still logs through `ce_log` and `ce_fat` (the playbook keeps `ce_fat` until the writers are wired), so the log files keep their
  `LOGnnnnn` names and no RAM changes (no firmware object references them; `ce_sdm` is 3.5 KB, `ce_fs` 1736 and 548 per open file
  when the platform instantiates them).
  **Step 7 (ignidle)**: tune revision 9 (`tests/tune_fields_rev9.txt`), 209 page-2 fields in rusEFI's names, storage types, scales
  and limits, read in place (the float copies of the four libraries, 10.9 KB, are gone). **ign** 720 declared bytes
  (`useSeparateAdvanceForCranking`, `crankingAdvance*`, `idleAdvance*`, the IAT and CLT correction tables, `ignTrims1..12_table`,
  the trailing spark, traction control, antilag, launch / nitrous retard, `sparkDwell*`, `dwellVoltageCorr*`, multispark, the
  rotational idle controller; 13 bits). **idle** 445 (`idleMode`, the target curve, the cranking and taper curves, the open loop
  tables, `idleRpmPid_*`, `idleTimingPid_*`, the PID multiplier table). **boost** 367 (`boostType`, `isBoostControlEnabled`, the gates,
  `boostTableOpenLoop` / `boostTableClosedLoop`, the temperature curves, `gearBasedOpenLoopBoostAdder`, `boostPid_*`). **vvt** 506 beside
  the MAP cam's 5 (`auxPid1/2`, `vvtTable1/2`, the advanced mode's curves, `vvlController_*`). What the libraries read that is not new:
  the main table, its axes, the cranking rpm, angle and dwell and the fixed timing mode are **page 1's** (`ign`, `ign_map`, `ign_rpm`,
  `crank_rpm`, `crank_advance`, `crank_dwell`, `timing_mode`, `fixed_adv`; their ranges are narrower than rusEFI's: -10 .. 40 degrees of
  fixed timing), the second ignition table is page 4's, the ignition, boost and target AFR blends are the blend area's, `twoStroke` is
  sys's. rusEFI S32 fields whose limits are not negative (`launchRpmWindow`, `ALSIdleAdd`, `vvlController_minimumTps`) are U32 (the same
  wire bytes), a float with a display scale in the rusEFI .ini (`vvtAdvPFactor*`, x100) holds the real value. Pins and frequencies
  (`boostControlPin`, `vvtPins`, `boostPwmFrequency`, `vvtOutputFrequency`) are not new fields: the hardware layer keeps page 1's `pin_boost`,
  `pin_vvt`, `boost_hz`, `vvt_hz` and the libraries take "pin ok" as an input.
  **Shared code**: `ce_fpid` (rusEFI's `Pid`, `PidIndustrial`, `PidCic`: one canonical PID, from ignidle's `ce_ctlf` split; the settings are
  the tune's `pid_s` members, `CE_FPID_VIEW` makes the 28-byte view a library reads), `ce_blend` (rusEFI's `calculateBlend` over the 14
  blend instances, `CE_GPPWM_*`: fuel2 adds its second tables and fuel users to this file at step 8), `ce_thelp` (`setLinearCurve`,
  `setRpmBin`, `setRpmTableBin`: for the defaults), `ce_f3d` is `ce_tab2_*`. A PID view and a library's derived values are rebuilt on every
  call that runs them (`ce_ix_config_changed`, `ce_bx_config_changed`, `ce_vx_snapshot` compare for the PID reset). **Behaviour of the port
  that changed to rusEFI's**: `idleMode` starts as `IM_MANUAL` (the port's library started AUTO), the boost closed-loop part is always the
  int8 channel with its wrap (the port's `cl_wrap` saturation option is gone). Defaults are `ce_p2_<area>_defaults` (values taken from the
  port's own `ce_*_defaults`; `tests/test_fxdef.c` compares the two, the only difference `idleMode`). The ported tests keep their numbers:
  `tests/fx_ignidle.c` holds the old float structs and the wrappers that write them into a tune (rounded to the storage, as rusEFI
  stores them) and call the library; the inputs that cannot be stored are set to the field's limits and listed in the test comments
  (`multisparkMaxExtraSparkCount` is 1..5, the closed loop table is even, `vvtTable1/2` are int8, the main table is -20 .. 60 degrees,
  `fixed_adv` -10 .. 40). **Output channels** 1160 - 1229 (`tractionAdvanceDrop` ... `ignBlendYAxis4`, `ignFlags`), 1240 - 1277 (`idleState`,
  `baseIdlePosition`, `idleClosedLoop`, `currentIdlePosition`, `idleTargetRpm`, `idleEntryRpm`, `idleExitRpm`, `targetRpmByClt`, `targetRpmAc`,
  `idleFlags`), 1288 - 1311 (`boostControlTarget`, `boostOutput`, `openLoopPart`, `luaTargetMult`, `luaOpenLoopAdd`, `luaTargetAdd`,
  `openLoopYAxis`, `boostControllerClosedLoopPart`, `boostFlags`), 1360 - 1368 (`vvtTargets1..4`, `vvtOutput1..4`, `vvlFlags`), published by
  `ce_ignidle_publish` into a `ce_ignidle_out` the platform points `ce_engine.ig` at (none: zero). The channel block's free bytes are
  1424 - 1535. **Not wired**: no engine or platform code calls the four libraries (cefi's own ignition, idle, boost and VVT in `ce_engine.c` /
  `ce_aux.c` and their page-1 fields are as before; the retirement batch R7 and its migration are not done), so the firmware is
  unchanged by this merge but for the tune and the channels; `sa_ignidle` stays in the budget link until the libraries are instantiated.
  **Tests**: the host test count is 735429 with digest 2d6844c8 (armtest: identical). The Cortex-M4 test's static data (the log and SD tests'
  RAM disks hold records of every channel, the SD card test's sparse card, the tune fixtures) no longer fits the 4 MB SRAM of the QEMU board:
  `src/plat/qemu/mps2.ld` keeps the stack and `.data` in the 4 MB SRAM and puts `.bss` in the board's 16 MB PSRAM (0x21000000).
  Firmware (./build.sh fw, miata-ecus) after step 7: text 379312, data 12, bss 80108; Lua heap SRAM 54296 + CCM 3144 = 57440, +2144 over CE_LUA_HEAP_MIN.
  Behaviour changes: the key-on prime follows rusEFI (due `primingDelay` 0.5 s + 100 ms after key-on, none without a coolant
  reading, in flood clear, under a fuel cut or while the engine turns; it was drv_delay + 50 ms and ignored those); an unknown
  TunerStudio command drops sync; replies up to 2048 bytes; the MLG log number space is shared with the tooth logs; the SD log
  rate default is rusEFI's 50 Hz (cefi ran 20); a tune that selects the MAP cam, two-stroke, a no-sync shape or kick-start
  now runs it.

  **Step 8 (protfuel, fuel2, transient, cylfuel)**: tune revisions 10 - 13 (`tests/tune_fields_rev10.txt` .. `rev13.txt`), 229 page-2
  fields in rusEFI's names, storage types, scales and limits, read in place (the float copies of the libraries, about 12 KB, are gone).
  **protfuel** (rev 10, 101 fields): **prot** area (91; the area is 471 bytes of its 640): `isInjectionEnabled`, `isIgnitionEnabled`,
  `rpmHardLimit` and its hysteresis, the soft limit, `useCltBasedRpmLimit` with `cltRevLimitRpmBins/Rpm`, `boostCutPressure`, the oil pressure
  protection (`minimumOilPressure*`, `maximumOilPressure*`), the injector duty limits, `launchActivationMode`, the launch speed, TPS, rpm
  threshold and cuts, the shift torque reduction (`torqueReduction*`: modes, three gear x X tables, three axis selectors), nitrous
  (`nitrous*`), antilag (`antiLag*`, `ALS*`, the fuel table), `tractionControlEtbDrop`, DFCO (`coastingFuelCut*`, `dfco*`); `mc33_t_hold_tot`
  in gdi; the LTFT settings in fuel2 (`ltft_enabled`, `ltft_correctionEnabled`, `ltft_deadband`, `ltft_maxAdd/Remove`,
  `ltft_timeConstant1..4`). What the ignition library declared first is read where it is: `launchControlEnabled`, `enableLaunchRetard`,
  `launchSmoothRetard`, `launchTimingRetard`, `launchRpm` (factory 3000) and its window (500), `launchCorrectionsEndRpm`,
  `torqueReductionEnabled`, `nitrousControlEnabled`, `nitrousIgnitionRetard`, the traction control and antilag ignition tables, `kickStartCranking`.
  Limits widened to the storage where rusEFI's own default is outside its `.ini` limit and the ported tests use it: `torqueReductionTimeTable`
  0.., `nitrousMaximumAfr` 0.., `launchTpsThreshold` 0.., `dfcoRetardRampInTime` ..25.5. Enum fields keep rusEFI's INVALID labels. The pins
  (`launchActivatePin`, `clutchDownPin` is already lua's bit, ...) stay the hardware layer's: the libraries take switch states as inputs.
  **fuel2** (rev 11, 72 fields): fuel2 area (753 of 1072 declared bytes with LTFT): `enableStagedInjection`, `injectorStaging*`,
  `injectionTimingMode`, `injectionPhase` 16x16 (factory -400), `injPhase*Bins`, the short-term trim settings (`fuelClosedLoopCorrectionEnabled`,
  `stftIgnoreErrorMagnitude`, `useEngineStateMachine`, `stateBasedStft`, `noFuelTrimAfter*`, `stft_*`, `stft_cellCfgs1..4_*`,
  `cylinderBankSelect1..12`: stored 0 or 1, shown as bank 1 or 2 by the .ini's translate 1 and limits 1..2, as rusEFI; `msq2cefi`, `mkini` and the fx_put test helper add the translate from `ce_translate_tab` (ce_cfg.c, the field names with their translate, read through `CE_FIELD_TRANSLATE(field)`); a further translated field is one more row of that table, rusEFI's generator would carry it as field data in the X-macros), `injectorSecondary_*`, `injectorFlowAsMassFlow`, `secondaryInjectorCompensationMode` and
  reference pressure; prot area (19): `lambdaProtection*`, `lambdaMaxDeviation*`, `rollingLaunch*`. The second VE table is page 4's, the
  blends the blend area's (`ce_blend` is ignidle's; fuel2 adds `ce_second_ve`, `ce_ve_blends`, `ce_target_lambda_blends`). The injector model keeps a
  160-byte view of one injector (`ce_inj_configure_secondary`; the primary's rusEFI fields arrive with gdi).
  **transient** (rev 12, 29 fields): accel area (784 of 784): `accelEnrichmentMode`, the TPS accel settings and tables, the rpm correction, the
  predictive MAP blend, the flex transient (`flexAeMult`), the cranking fuel (`cranking*`: cycle tables, CLT and TPS curves, flex table). `ce_accel_view`
  builds the library's pointers into the tune (no table is copied); `cranking.rpm` is page 1's `crank_rpm`.
  **cylfuel** (rev 13, 27 fields): `timing_offset_cylinder1..12` (ign), `fuelTrims1..12_table`, `fuelTrimLoadBins/RpmBins` (fuel2) and cefi's
  own `wallWettingPerEvent`. `ce_cyl_view` builds the engine's `ce_cyl_cfg` (12 offsets copied, the trims pointed at; 120 bytes on ARM); the platform sets `eng.cyl`
  from it, so the per-cylinder trims, odd fire offsets, two coils (ign mode 3), single point (inj mode 3) and the per-injection film run in the
  engine, on the engine's cycle (`ce_cyl_tdc_cdeg` takes it: 360 degrees on a two-stroke, where two coils run as coil on plug and an odd fire offset uses the one-turn paths); an odd-count four-stroke on coil on plug now fires as rusEFI's useOddFireWastedSpark before the cam is seen (PARITY row 16). The tune still refuses an odd count on wasted spark. msq2cefi maps rusEFI's "Two Distributors" and "Single Point".
  **LTFT page 0x0200**: `ce_ltft_page_read/write`, the record CEF5 (`ce_ltft_load_record`, `ce_ltft_src`); the platform holds `ce_ltft_state`
  (2048 bytes, SRAM) and `ce_ltft`, loads the record at boot (none or refused: zero), answers the page hooks and stores the record two seconds after
  the engine has stopped when TunerStudio or the learning changed it; there is no burn. The signature is `p4096+256+2048+1268+8192+26624`.
  **Channels**: prot 272 - 299 (limp, launch, torque reduction, nitrous, antilag, DFCO), fuel2 408 - 445 (LTFT, lambda monitor, rolling launch,
  STFT, staging, injection offset), accel 1424 - 1453 (`accelFlags` and the rusEFI `tps_accel_state_s`, the predictive MAP): published by
  `ce_fuelout_publish_*` into a `ce_fuelout` the platform points `ce_engine.fo` at (none: zero; the free bytes of the block are 1488 - 1535).
  **Not wired**: nothing runs `ce_limp`, `ce_launch`, `ce_dfco`, `ce_ltft` (learning), `ce_stft`, `ce_lmon`, `ce_roll`, `ce_inj` staging, `ce_accel`,
  `ce_pmap` or `ce_crank_fuel3` in the engine yet (cefi's own limiter, DFCO, launch, trim and enrichment keep running); `sa_fuel2` (524 bytes then, 728 measured since: the protection, launch, trim and fuel states) and `sa_transient` (1200 bytes, ARM sizeof: `ce_accel` 636, `ce_fuelout` 228, `ce_pmap` 60 and the views
  `ce_accel_cfg` 72, `ce_crank_cfg` 44, `ce_inj_cfg` 160) stay in the budget link until wiring instances them. **Tests**: `tests/fx_prot.c` and `tests/fx_f2.c` (the old float structs, their defaults, the write into
  the tune and the wrappers: `test_prot`, `test_fuel2` keep their numbers; the differences are the storage's, listed in the merge commits);
  `test_fxdef_prot` / `test_fxdef_f2` compare the tune's defaults with the old ones; the libraries are in the tune fuzz. Firmware (miata-ecus)
  after step 8 (with the review fixes): text 409392, data 12, bss 85000; Lua heap SRAM 53088 + CCM 2584 = 55672, **+376** over `CE_LUA_HEAP_MIN`
  (the first projection, +1584, left out the 1200 bytes of `sa_transient`; the plan's figure is +332). `ce_ltft_state` is 2056 bytes (the 2048 of trims and an 8-byte hold for an element a TunerStudio chunk splits).

  **Step 9a (etb, thrmodel, gdi)**: tune revisions 14 - 16 (`tests/tune_fields_rev14.txt` .. `rev16.txt`), 107 page-2 fields in rusEFI's names,
  storage types, scales and limits (the generated ini's limits), read in place. **etb** (rev 14, 42 fields; etb area 328 declared bytes and
  5 bits of 400): `etbFunctions1/2`, the PID `etb_*` and `etbWastegatePid_*` (pid_s as seven fields each), `etb_iTermMin/Max`,
  `etbIdleThrottleRange`, `ALSEtbAdd`, `etbFreq`, `etbRevLimitStart/Range`, `etbMinimumPosition/MaximumPosition`, `etbJamDetectThreshold`,
  `etbJamTimeout`, the bias curves (`etbBias*`, `dcWastegateBias*`), the pedal map (`pedalToTps*`), the second throttle's trim
  (`throttle2Trim*`) and the five flags (`disableEtbWhenEngineStopped`, `pauseEtbControl`, `etb_use_two_wires`, `stepperDcInvertedPins`,
  `useHbridgesToDriveIdleStepper`). The traction control tables are the prot and ign areas' (`tractionControlEtbDrop`, `...SlipBins`,
  `...SpeedBins`), the throttle and pedal calibration the sens area's. `etbFunctions1/2`, `etbFreq` and the three bridge bits (one byte each: the
  restart-bit lint) are restart fields, in one run of bytes (8330 - 8336) so that the hold spends one range on them; the
  restart fields now need 68 ranges and **`CE_HOLD_RANGES` is 72** (`ce_tune` 1636: +64 bytes of CCM). **thrmodel** (rev 15, 8 fields): the effective
  area table (`throttleEstimateEffectiveAreaBins`, `...Values`, etb area, 48 bytes) and the modeled-flow idle in the idle2 area (`modeledFlowIdle`,
  `idleMaximumAirmass`, `idleFlowEstimateFlow/Position`, `airmassToTimingBins/Values`, 41 bytes and a bit); `cylindersCount` and
  `useIdleTimingPidControl` are read where they are. **gdi** (rev 16, 57 fields): the pump (`hpfpCamLobes`, `hpfpCam`, `hpfpPeakPos`,
  `hpfpMinAngle`, `hpfpActivationAngle`, `hpfpPumpVolume`, `hpfpPidP/I`, `hpfpTargetDecay`, the lobe profile, deadtime, target and compensation
  tables), the MC33816 and the external module (`mc33_*`, `externalRusEfiGdiModule`), the HPFP fuel mass compensation, the valve and chip pins
  (`hpfpValvePin` and its mode, `mc33816_cs/rstb/driven/flag0`, `mc33816spiDevice`: restart fields in one run, 15134 - 15145) in the gdi area
  (626 declared bytes and 2 bits; its budget grew from 624 to 640 and the spare area's shrank from 216 to 200); the primary injector's deadtime
  (`injector_battLagCorr*`), flow linearization (`injectorFlowLinearization*`, rusEFI's 2 x 2), `fuelReferencePressure`,
  `fuelPressureSensorMode`, `injectorCompensationMode` (a restart field) and the two bits in the fuel2 area (78 bytes: 1039 of 1072 declared),
  `FuelHighPressureSentType/Input` in the sens area. cefi's page-1 `fps_comp` / `fps_ref` (fixed rail compensation) are unchanged and keep running the
  engine; the rusEFI fields are what the GDI libraries read, and the engine moves to them when it is wired (the page-1 pair retires then, as the R7
  batch of the idle and ignition settings will). `ce_tab` has a U32 type now (the deadtime table's pressure axis).
  **Duplicates**: the Biquad is `ce_biquad` (thrmodel's Q check was already in it), tanf_taylor `ce_tanf_taylor`, the PID `ce_fpid` (the throttle's
  view of the pid_s members; the rusEFI PID tests are `tests/test_fpid.c`), ExpAverage, SmartExpAverage, LinearFunc, the redundant and Ford pairs,
  initTps and the tps and pps filters are the sensor registry's (`ce_etbsens` is deleted; its tests of them are `tests/test_sens.c`), the limp state
  is `ce_limp` (`ce_limp_report_etb_jammed`, `ce_limp_fatal_error`, `ce_limp_allow_etb`; the GDI cut reasons 18 and 21 are its `CE_CLR_GDI_*`),
  the interpolation helpers are `ce_tab` (`ce_hpfp_interp3` and the float tables are gone), and the high pressure sensor is the registry's
  `FuelPressureHigh` (`ce_hpsens` is deleted: `ce_gdi_hp_can_init` and `ce_gdi_hp_sent_conv` are the two other sources' registrations). The TLE9201
  protocol stays in `ce_dcm` until drv-io merges (its `ce_tle9201` is the canonical one). **Where rusEFI's behaviour was reachable**: the throttle 2
  trim axes start at zero, the injector deadtime table is stored at 0.01 ms and 0.1 kPa as rusEFI stores it (rusEFI's `InjectorModel.Deadtime` passes
  on the stored table: 1.19 and 0.73 against 1.18 and 0.72 within EPS2D), the modeled idle forces closed loop and uses a cranking taper of 1.
  **Channels**: etb 512 - 607 (throttle 1's `electronic_throttle_s`, `etb1DutyCycle`, `etbStatus`, `wastegateDcStatus`) and 1456 - 1511 (throttle 2),
  1512 - 1519 (`throttle_model_s`, "Air" prefix), published by `ce_p2_etb_och` from the `ce_etbs` and `ce_thr` the platform points `ce_engine.etb` and
  `.thr` at; idle 1280 - 1283 (`idleTargetAirmass`, `idleTargetFlow`, from `ce_ignidle_out`); gdi 880 - 927 (`high_pressure_fuel_pump_s` with the
  "GDI" prefix, `highFuelPressure`, `rawHighFuelPressure`, `gdiStatusFlags`) from a `ce_gdi_out` at `ce_engine.gdi`; none set: zero. The accel area's
  extension is 1424 - 1455 now (it uses 1424 - 1453); the block's free bytes are 1520 - 1535. **Not wired**: no engine or platform code runs `ce_etbs`, `ce_thr`,
  `ce_hpfp`, the GDI frames or the PT2001 driver (the engine's own throttle-less control, idle valve and fixed rail compensation run as before);
  `sa_etb` and `sa_gdi` (1428 and 450 then, 1368 and 320 measured since) stay in the budget link until wiring instances them. **Tests**: `tests/fx_etb.c` and `tests/fx_gdi.c` hold the old
  settings structs, their defaults and the write into the tune (every library call goes through a macro that writes the fixture first, rounded to the
  stored type); `t_defaults` and `test_defaults` compare the tune's defaults with them byte for byte; `idle_connection` (test_thrm.c) checks the
  idle library with and without the modeled flow on the same engine state; the libraries are in the tune fuzz. Firmware (./build.sh fw, miata-ecus)
  after step 9a: text 424984, data 12, bss 86152; Lua heap SRAM 53088 + CCM 2504 = 55592, **+296** over `CE_LUA_HEAP_MIN` (step 8: +376; the 80 bytes
  are the 8 more hold ranges and the last bytes of the area-table growth).

  **Step 9b (can, can2, candash)**: tune revisions 17 - 19 (`tests/tune_fields_rev17.txt` .. `rev19.txt`), 38 page-2 fields in rusEFI's names and
  types, all live (none is a restart field: the hold table has no free range, `CE_HOLD_RANGES` is unchanged; `ce_canio_configure` applies them whenever the
  checked tune changes). **can** (rev 17, 13 fields; 9 of the area's 56 bytes and bits): `canBaudRate`, `can2BaudRate`, `can3BaudRate` (can_baudrate_e), `canVssNbcType`,
  `canVssScaling` (U16 x0.0001), and the bits `can1/2/3ListenMode`, `enableCanVss`, `canInputBCM`, `consumeObdSensors`, `canReadEnabled`, `canWriteEnabled`
  (byte 10246). `ce_cb_cfg`, `ce_canvss_cfg` and `ce_obd_cfg` are gone; the VIN of OBD mode 09 is the misc area's `vinNumber`, the calibration id the firmware's
  version string (no tune field: rusEFI has neither). **can2** (rev 18, 11 fields, bytes 10247 - 10249): `canSniffer1..3_read`, `_listenOurs`, `_handleInjected`,
  `canSnifferIncludeBus` (default on), `canSnifferTxBus`; `listenOurs` defaults to 1 on every bus (setDefaultCanSettings). **candash** (rev 19, 14 fields; 12 of 16
  bytes): `canNbcType`, `canBroadcastUseChannel`, `canWbo1_*` and `canWbo2_*` (type, reId, aemId), `imuType`, `msIoBox0_id` and `_vss`, and the bits
  `enableAemXSeriesEgt`, `useSpiImu`, `widebandOnSecondBus`; the MS broadcast id (1512), the I/O box period (20 ms) and bus (0) are rusEFI's constants, the AEM smoothing is the sens
  area's `afrExpAverageAlpha`, `canBaudRate` is the can area's. Placement: `msIoBox0_id` and `msIoBox0_vss` are in the candash area (11017 - 11018), not the chips area amendment A planned for them (chips: candash 4); they fit the
  16-byte candash budget, and the chips area keeps its 4 bytes for chips-a/b (move them there only if candash ever needs the room). The rusEFI wideband id is
  `canWbo1_reId` (the id of `ce_rcan_accept`, 0x190 + 2 * id: rusEFI's list labels ID9 - ID16 as 0x200 - 0x20F, but AemXSeriesLambda::getReCanId decodes 0x1A0 - 0x1AF; the ini
  lists the ids that are decoded). The page-1 byte `wbo_idx` (1700, 0 - 7) is retired at revision 19: read-only, out of the ini and the .msq, and a page 1 stored before
  rev 19 moves its value to `canWbo1_reId` on load (unless the stored settings page is already rev 19: its value wins); the byte reads 0 and is never reused. Downgrade
  after a burn: older firmware sees id 0 (re-import the .msq). `egt1..6` are x0.25 deg C (PACK_MULT_EGTEMPERATURE 4). The platform restarts a CAN controller whose bit
  rate or listen mode changed (`ce_canio_configure` returns 1). **One CAN stack, `ce_canio`** (4116 bytes on the ARM build, SRAM: the CCM has 5280 free and the
  Lua heap region 0 is what it takes from): the bus layer (`ce_cbus`, queues for `CE_CB_BUSES` buses: 2 in the firmware, 3 in the tests: 896 bytes each), the wideband and
  broadcast, OBD-II, CAN VSS and sensors, the dashes, the AEM receivers, the IMU, the I/O box, the ECU control packets and the SLCAN session; `build.sh` drops the `sa_can` and `sa_candash` stand-ins.
  The STM32F4 platform runs it (`can_service`: receive, `ce_canio_service` every loop, the controller's bit timing and listen-only mode from the tune; a changed rate restarts the controller). The
  SLCAN session is entered with the console command `slcan` (rusEFI has a second USB serial port; here one port: TunerStudio is off until the host closes the terminal with `C`
  or the link drops), its trace ring is the big buffer (`CE_BB_SNIFFER`). **Channels**: can 608 - 615 (`canReadCounter`, `canWriteOk`, `canWriteNotOk`: rusEFI's, the
  sum over the buses, 64000 at most; `canTxDrops`), candash 672 - 725 (`aemLambda1/2`, `aemSmoothedLambda1/2`, `aemState1/2`, `egt1..6`, `accelerationLat/Lon/Vert`, `gyroYaw`,
  `ioBoxState`, `ioBoxAdc1..7`, `ioBoxTach1..4`), published from the `ce_canio` at `ce_engine.canio`. **Duplicates**: `CanCycle` flags, `CanCategory` and `CanInterval` of
  the dashes are `ce_cbus`'s (`ce_cdash_flags`, `CE_CANCAT_*`, `CE_CI_*` are gone: the dash takes the bus layer's cycle flags, so the 200-tick wrap is the bus layer's);
  `squirt_cycle` is cylfuel's `inj_spc`; the CAN sensors and CAN VSS are registry sensors (Rpm, Clt, Iat, Tps1, VehicleSpeed, WheelSlipRatio); the private OBD mode 01 of the old receiver is
  gone. **Where rusEFI's behaviour was reachable**: the request walk asks the newest listener first (TPS, IAT, CLT, RPM), the I/O box ping has DLC 1, the dash duty and the other sensors read
  zero on a failed sensor (getOrZero), a failed IAT/MAP/TPS/flex is 0 on the dashes. **Kept deviations**: the OBD supported-PID bitmaps list the next range and PID 0x10 (a scan tool
  can walk on; before the merge cefi's PID 0 bitmap had the next-range bit too), the throttle OBD sensor asks PID 0x11 (rusEFI asks PID 0x0F, a typo), the dash duty is the duty of the
  pulses the scheduler made (`inj_spc`; rusEFI's uses the configured mode). **Not wired**: the QC fixture frames and `ce_qc` (no output fixture), the I/O box's pins to a GPIO chip layer, the
  EGT values into the sensor registry, DTCs into OBD mode 03 (`ndtc` 0), TunerStudio over CAN. **Tests**: `tests/test_canio.c` (the wiring: gates by `canReadEnabled` and
  `canWriteEnabled`, the bus of each frame, the sensors in the registry, the dashes, AEM, EGT, IMU, I/O box, ECU control, the SLCAN session, the channels); the libraries' tests read the
  tune in place (`test_can.c`, `test_slcan.c`, `test_cdash.c`, `test_cdev.c`). Firmware (./build.sh fw, miata-ecus) after step 9b: text 447760, data 12, bss 90536 (proteus-f4 text 420744);
  Lua heap SRAM 53800 + CCM 2504 = 56304, **+1008** over `CE_LUA_HEAP_MIN` (step 9a: +296; the stand-ins `sa_can` 4556 and `sa_candash` 528 went, `ce_canio` 4116 came).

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
    about 1.2 KB, about 1 KB spare; the functions that keep a whole channel block on it are in the
    table's notes above). An MPU no-access region of 32 bytes at `__lua_ram_end` (the
    bottom of the margin, `hw_mpu_guard`) turns a stack overrun into a fault. It is a lock-up, not a clean
    reset: MemManage is not enabled, the HardFault entry stacks into the same region, so
    `Default_Handler` (outputs off) does not run and the watchdog (about 250 ms) resets the chip.
    A handler stack apart from the main loop's (PSP, MEMFAULTENA) would fix that; not done yet.
  - It is checked at link time: `./build.sh fw` links every firmware a second time with a
    stand-in object (`build/fw/<board>/budget/standin.c`) holding the measured RAM of **each
    unmerged branch** and the state objects of the libraries no platform instances yet (`sa_<name>`, the table above) and `cfg` grown to
    `CE_CFG_RAM_MAX` (`sa_cfg_growth`, in the CCM), and `--defsym=ce_lua_heap_min=55296`; it
    fails if that does not fit and prints what is left for Lua. **When a branch merges, its real
    objects replace its stand-in: delete that branch's line in `build.sh`, and not before, even
    with the Lua port linked.**
- A bigger page 2 is a one-number change (`CE_PAGE2_SIZE`) and needs no layout bump: a stored page
  2 that is shorter reads with the rest zero. The `spare` area is the headroom: 1024 bytes
  unassigned. Another 4096 bytes beyond it costs 4 KB of RAM.

- **Step 9c (chips-a, chips-b)**: tune revision 20 (`tests/tune_fields_rev20.txt`), 22 page-2 fields in the chips area (11520 - 11538, 19 of its 40 bytes) in
  rusEFI's names, storage types and limits: `tle8888mode` (U08 0..3), `mc33810maxDwellTimer` (U08 0..5), `mc33810Nomi` (U08 x0.25, 3..10.75, default 5.5),
  `mc33810Maxi` (U08 6..21, default 14), the chip selects `tle8888_cs`, `mc33810_cs`, `l9779_cs`, `tle6240_cs` (U16, cefi's plain pin numbers), their pin modes
  `tle8888_csPinMode`, `mc33810_csPinMode`, `tle6240_csPinMode` (U08 0..3), the SPI devices `tle8888spiDevice`, `l9779spiDevice`, `tle6240spiDevice` (U08 0..6) and
  eight bits in one byte: `useTLE8888_cranking_hack` (default on, as rusEFI's default_cranking.cpp), `verboseTLE8888`, `useTLE8888_stepper`,
  `mc33810Gpgd0..3Mode`, `mc33810DisableRecoveryMode`. Restart fields (11): the mode, the chip selects, the pin modes and the SPI devices; the rest is read at the chip's
  (re)init and is live (lint L-BIT2 would need a byte per restart bit). The TLE9104 has no tune field in rusEFI. `ce_tle8888_cfg` and `ce_mc33810_cfg` keep only the
  board's wiring; the drivers take the `ce_cfg` and read their settings in place. **Duplicates**: `CE_PIN_*` (brain_pin_diag_e) is `ce_chipdiag.h` only, `ce_chip.h` and
  `ce_cdev.h` include it (the I/O box's -1 and 1 became rusEFI's 0x80 and 0x20); the odd parity of the L9779 and TLE9104 frames is `ce_chip_odd_parity`; the wrap-safe time
  compare is `ce_chip_due`. **`ce_chips`** is the one platform interface for all five chips (`ce_chip_wire` board data, `ce_chips_io` four hardware calls naming the chip,
  `ce_chips_add` / `ce_chips_step` / `ce_chips_write`), **sized per board**: the board header (`src/boards/<board>/board.h`) defines `CE_CHIPS_N_TLE9104` (0..4) and `CE_CHIPS_HAVE_TLE8888`,
  `_MC33810`, `_L9779`, `_TLE6240` as plain digits and the object holds only those (the default, every chip, is 2432 bytes on the ARM build and is what the host tests use).
  Only the platform files see the board's include path, so `build.sh` reads those `#define` lines and passes them as `-D` to the core, the platform files and the budget
  link alike (one source of truth; a board that defines some gets all five, the rest at the defaults); `ce_chips_init` is also renamed by the configuration
  (`ce_chips_init_c<N>_<8888><33810><9779><6240>`), so a translation unit built with another configuration fails to link instead of zeroing a different size.
  Until step 10d `build.sh` linked the object as the stand-in `sa_chips` (848 bytes, TLE8888 + MC33810 + TLE6240, for a board that declares none). It is not a real board:
  rusEFI's Subaru EG33 is an F7 board (TLE8888 count 0, MC33810 count 2, TLE6240 1, MC33972 1). Parity gap: `ce_chips` holds one MC33810, rusEFI allows two. **Chip enables as data**: a wire's `en`, `rst`, `aux` say which of EN, RESN or reset and INJ_EN are
  wired. The TLE8888's and MC33810's and TLE6240's are driven by their drivers with each chip's own polarity (the TLE8888 IGN_EN and INJ_EN low while the chip is configured
  and high when it is ready; the MC33810's EN is active low: 1 while off, 0 when ready). The TLE9104's EN and RESN are board pins as in rusEFI (the alphax boards leave the
  chips' own pins Unassigned and the board drives TleEn and TleReset high before the chips start, no reset pulse): the first TLE9104 wire that lists them makes
  `ce_chips_add` drive them high once as push-pull outputs, before that chip starts, and no TLE9104 driver touches them, so the four chips of a 4K-GDI or Gold all
  boot and a failed chip never holds EN low for the others. **Time**: the stepped chips (MC33810, L9779, TLE6240) count milliseconds, which `ce_chips` derives from the
  microsecond clock as a counter of its own wrapping at 2^32 ms (`now_us / 1000` would stall their deadlines at the 71.6 minute wrap); a blocking frame (TLE8888, TLE9104)
  waits at most `CE_CHIPS_WAIT_TRIES` polls, a timeout ends the step's bursts and leaves the bus alone for `CE_CHIPS_BACKOFF_MS` (100 ms; the timeouts are counted in `blk_timeouts`), so a stuck bus costs one wait per period, not one per 1 kHz step. **Channels** 736 - 773: `smartChipRestartCounter`, `smartChipAliveCounter`, `mc33810spiErrorCounter`,
  `sparkDuration1..4` (rusEFI's) and cefi's `chipState`, `tle8888Resets/Errors`, `tle9104Resets/Errors`, `mc33810Faults`, `l9779Errors`, `l9779WdaFail`, `tle6240Updates`,
  published from `ce_engine.chips`; a Chips menu with the TLE8888, L9779, MC33810 and TLE6240 dialogs and a gauge category. **Review fixes taken**: the TLE8888 dump that
  starts as the window watchdog falls due, the MC33810 ignition bookkeeping inside the lock, `o_state_cached` from what was sent, the L9779 `o_state` volatile, the TLE6240
  direct inputs back to the written state before the OR mode, the L9779 output-failure test asserts exactly one CONTR0 and no CONTR2 and CONTR3. **Not wired**: the
  platform SPI, pin and timer glue and the boards' tables (the boards step), the TS "Reinitialize" buttons (`ce_chips_reinit`), the MC33810's dwell check and spark hooks
  in the engine, MC33972 and MC33816 (drv-io, gdi). Firmware (miata-ecus) text 451000, data 12, bss 90584; proteus-f4 text 423984; Lua heap SRAM 54536 + CCM 2496 = 57032,
  **+1736** over `CE_LUA_HEAP_MIN` (step 9b: +1008; the plan's figure at the full merge is +332; before the per-board sizing the superset object gave 55464, +168).
  **Second review round**: the shared TLE9104 EN / RESN as above (test: four emulated chips that answer only while RESN is high all reach READY), the wrap-safe ms counter
  (test across 0xFFFFFFFF), the bounded blocking wait, the TLE8888 cranking hack's first-300 ms deviation documented (rusEFI's static reset time starts at 0), the dead `J_WWD`
  removed, a dump requested during a dump no longer reports the older one as done, the exact eighth-cycle -5 / +5 step of the L9779 error-count saturation, the MC33810 and
  TLE6240 lock-hook tests, the MC33810 settings test through the spark frame. **Step 10 (boards)**: `smart.h` has `CHIP_NKINDS` at 7, the number `ce_chips.h` gives the
  L9779; add `CHIP_L9779 7` and make `CHIP_NKINDS` 8 when the boards merge.

- **Step 9d (actuators)**: tune revision 21 (`tests/tune_fields_rev21.txt`), 158 page-2 fields in rusEFI's names, storage types, scales and
  limits (the generated ini's), read in place through views (`cea_*_view`, `ce_act_view.c`: the scalars as the stored integers, every table a pointer
  into the tune, a PID the seven `pid_s` members of `CE_FPID_VIEW`). **act area** (131 fields, 754 of 760 declared bytes): the hardware in one run of
  restart fields (24320 - 24335: `fuelPumpMode`, `fuelPump2PinMode`, `fuelPump2Pin`, `auxValves1/2`, `gppwm1..4_pin`), then the fans (`fanOnTemperature`,
  `fanOffTemperature`, `fan2On/OffTemperature`, `disableFan1/2AtSpeed` and `...Hysteresis`, `fan1/2PwmFrequency`, `fan1/2TempBins`, `fan1/2PwmValues`,
  `fan1/2Min/MaxPwm`, `fan1/2SoftStartSec`, `fan1/2AcMode`, `fan1/2AcPressureOn/Off`), the A/C (`maxAcRpm` x50, `maxAcTps`, `maxAcClt`, `minAcPressure`,
  `maxAcPressure`, `acPressureEnableHyst` x0.5, `acDelay` x0.1, `acRelayAlternatorDutyAdder`), the fuel pump (`startUpFuelPumpDuration`, `secondaryFp*`,
  `fuelPumpPwmFrequency`, `fuelPumpMin/MaxDuty`, `fuelPumpControl_*` (pid_s), `fuelPump_iTermMin/Max`, `fuelPumpReliefMaxInjectedMass`,
  `...EngageOverpressure`, `...RecoverOverpressure`, the two 4 x 4 tables and their bins), the alternator (`alternatorControl_*` (pid_s),
  `alternator_iTermMin/Max`, `alternatorPwmFrequency` as U32 0 - 3000: rusEFI's int, cefi has no S32, the 4 x 4 voltage table x0.1 and its bins), the tach
  (`tachPulsePerRev` x0.001, `tachPulseDuractionMs`), the speedometer, seven flag bits in one byte (`disableFan1/2WhenStopped`, `fan1/2PwmEnabled`,
  `fuelPumpAggressiveRelief`, `isAlternatorControlEnabled`, `tachPulseDurationAsDutyCycle`) and the four GPPWM channels (`gppwm1..4_*`: duty on error, PWM
  frequency, the on and off duty, the two axes, the 8 + 8 bins and the 8 x 8 table x0.5, the Map3D on the raw integers). The other areas: sens 8 (`cel_*_v`
  at 5168 - 5175), sys 3 (`benchTestOnTime` x0.01, `benchTestOffTime` x0.1, `benchTestCount` at 8096 - 8103), idle2 12 (`ltitEnabled`, the six U08 settings,
  `ltitClampMin/Max`, `ltitIntegratorThreshold`, `ltitSmoothingIntensity`, `ltitTable` x0.1; `cltIdleCorrBins` is the idle area's) and vvt 4 (`acrPin`,
  `acrPin2` as restart fields, `acrRevolutions`, `acrDisablePhase`; the advanced mode's curves and its `vvtIntake/Exhaust_iTerm*` were declared by ignidle). The
  script curves (`scriptCurve1/2`, 256 bytes) are the Lua area's, read by the aux valves. **Defaults** are rusEFI's (`ce_p2_act_defaults`), with the
  documented deviations: `fan1AcMode` and `fan2AcMode` are Relay (rusEFI: Disabled), the LTIT fields are the smallest legal values (rusEFI's are 0, below the
  limits the tune keeps: `ltitEmaAlpha` 1, ..., `ltitClampMax` 250, `ltitTable` 100 %, which the library takes up as the same 100 % start). **Duplicates**:
  `ce_dsp` is the software knock's again (the actuators' copy is gone): TinyMT is `ce_tinymt`, the biquad `ce_biquad`, the exponential average `ce_expavg`,
  tanf_taylor `ce_tanf_taylor`, the PID `ce_fpid` (the fuel pump, alternator and advanced VVT run on it: `i_term_min/max` and `err_amp` as the
  libraries set them), the interpolation `ce_tab` (the fan curve, fuel pump and alternator tables are read in place, `ce_tab_bin_*` is the new public getBin for
  Map3D and the LTIT), the CRC-8 of the Honda K-line is `ce_crc8` (new, drv-sens will use it). The actuators' Timer, Hysteresis, Deadband and pin helpers
  stay in `ce_act_base.c` (drv-io's `ce_dtimer` replaces the Timer when it merges). **Wired**: the engine runs the two fans every 50 ms from `ce_aux_slow`
  (`ce_engine.fanrt`) and drives the output as a relay or a PWM duty; the rest is library and channels. **Channels**: the output block grew to 1664 bytes
  (`CE_OCH_SIZE`; the signature says `och1664`): act 1536 - 1599 (rusEFI's `fan1`/`fan2` `fan_control_s`, `ac_control_s`, `fuel_pump_control_s`, the GPPWM
  outputs and axes, flag words with the ini's bit channels), published from the engine's fans and a `cea_rt` the platform points `ce_engine.act` at. **Tests**:
  `tests/fx_act.c` holds port-actuators' settings structs and defaults and writes them into the tune before every call (rusEFI's numbers are unchanged:
  `tests/test_act.c`), the tune's defaults are compared byte for byte with the old ones, the libraries are in the tune fuzz (`fz_act_run`). The
  restart fields are 145 (hold: unchanged `CE_HOLD_RANGES` 72, the 11 new fields are two runs). Behaviour changes: PARITY.md, "Integration step 9d".

- **Step 9d (tcu)**: tune revision 22 (`tests/tune_fields_rev22.txt`), 94 fields in the tcu area (616 of 616 bytes, 25344 - 25959), rusEFI's names, storage types and
  limits: **the hardware in one run of restart fields** (tcuEnabled, `gearControllerMode`, `transmissionControllerMode`, the six `tcu_solenoid` pins and
  modes, the TCC on/off, TCC PWM, line pressure and 3-2 solenoid pins, modes and frequencies, the two button pins and modes, the six range input pins, modes and
  ADC channels, the shaft sensor pins, teeth and filters: 54 restart fields, one hold range), then `tcu_shiftTime` (ms), `tcu_rangeSensorBiasResistor`,
  `tcu_rangeSensorPulldown`, `tcuSolenoidTable` (6 x 10), `tcu_pcAirmassBins` (x5) and the twelve `tcu_pcVals*`, `tcu_tccTpsBins`, `tcu_tccLockSpeed`,
  `tcu_tccUnlockSpeed`, `tcu_32SpeedBins`, `tcu_32Vals`, `tcu_shiftTpsBins`, the six `tcu_shiftSpeed*` and the eleven `tcu_range*` float arrays. rusEFI's pins are U16
  (2 bytes, 20 pins), cefi's plain ids; the report's one-byte pins were corrected. **Defaults** are rusEFI's: zero but `tcuInputSpeedSensorTeeth` 1,
  `issFilterReciprocal` 2, the output shaft's teeth 1 and filter 3. `ce_tcu_preset_4r70w` writes configureTcu4R70W on the tune. **Read in place**: `ce_tcu_view` (scalars by
  value, every table a pointer); the port's flat `ce_tcu_tune` and its `ce_tcu_bind` are the test fixture (`tests/fx_tcu.c`: it writes the old struct into a tune and
  views it; the tune's defaults and preset are compared with the old ones byte for byte). **Duplicates unified**: the tanf_taylor and the biquad of the shaft sensors are
  `ce_tanf_taylor` and `ce_biquad`; the shaft speed sensors are the sensor layer's `ce_freqsens` with the shaft converters (the port's `ce_tcu_shaft` is deleted; the
  layer's configuration reads the tune: `ce_p2_sens_scfg`), the range sensor's ResistanceFunc is `ce_cv_res`, the table interpolation is `ce_tab` (`ce_curve_u08_u08`).
  The microsecond Timer stays private to ce_tcu.c (drv-io's `ce_dtimer` is millisecond-less; the actuators' is in milliseconds). **Wired**: `ce_tcu_rt` (the platform
  instantiates it and sets `ce_engine.tcu`: stm32f4 does, 204 bytes of SRAM) and `ce_tcu_step`, called by `ce_aux_slow`, run the controllers every 50 ms (20 Hz) while
  tcuEnabled; the solenoid and PWM outputs, the buttons and the digital range pins are not mapped to pins (the tune's ids are not mapped by any platform), and the shaft edges
  need the platform to call `ce_sensors_iss_edge` / `ce_sensors_oss_edge`. **Channels** 1600 - 1620 (tcu_controller_s, `ISSValue`, `issEdgeCounter`, `outputShaftSpeed`).
  Output block 1664 bytes. The restart fields are 199 and **`CE_HOLD_RANGES` is 80** (`ce_tune` +64 bytes of CCM). Not done: the range ADC's rusEFI low-pass, the tcusolbench console command, a Lua TCU binding.
- **Step 11a (f7, f7boards)**: tune revision 23 (`tests/tune_fields_rev23.txt`), 27 BITs in the boards area, bytes 14636 - 14639: rusEFI's board switches (`board_engine_configuration.txt`,
  `board_config.txt`) of the alphaX boards: the seven of the alphaX Silver and rev A at 14636 (the Gold has five of them, the 4chan and 8chan one), then the 4chan's, the 8chan's and the Gold's. They are live: `hw_board_controls`
  writes a board's pins (`BOARD_CONTROLS` in its `board.h`) when a checked tune is taken over; a switch on a pin that is also an output with a job is left to the output. Not added: rusEFI's
  `etbIo` pins (no platform drives an H-bridge yet; the bridges are board data, `BOARD_ETBS`).
  **Landed on port-integ** (after step 10d): the seven bits at 14636 are step 10d's (revision 27, one copy); the other 20 (`boardUseTachPullUp` ..
  `boardEnHall6PullUp`, bytes 14637 - 14639) are **revision 28** (`tests/tune_fields_rev28.txt`; 23 on the branch). The F4 alphaX 2chan, 4chan, 8chan and 8chan rev A
  drive them too (`BOARD_CONTROLS`, the pins of rusEFI's board files; the D2 pull-down shares its pin with output 21 on both 4chan builds: it follows its bit while the output has no job, `hw.c` `ctl_write` on the F4 and the F7). The
  year preset (`ce_cfg_preset_board`) keeps step 10d's list (outputs, MAP / TPS, thermistor tables, bias resistors), runs the board's hook in full when
  there is one (with no hook the chips area and switch bits are kept as the tune had them), then the car (`miata`) and the year. The F7 boards share
  `src/plat/stm32common/main.c` with the F4, so every console, CAN, USB drive and bootloader path is the same code; F7 RAM: proteus-f7 Lua heap SRAM
  258688 + DTCM 66976 (the least allowed 245180).
- **Step 11c (at32, hwmisc)**: no tune fields and no new revision. Five output channels in the misc area: `rtcUnixEpochTime` (U32, 504),
  `internalVref` (S16 mV, 508) and `internalMcuTemperature` (S08, 510), after `hp` and `torque` (500 - 503, step 10b); on the branch
  `rtcUnixEpochTime` was at sys 1156, which step 10b gives `errorFlags`, `resetCause` and `bootCount` (1156 - 1159), so it moved to misc.
  `ce_engine` grows by 8 bytes (`rtc_epoch`, `mcu_vref_mv`, `mcu_temp`). **Landed on port-integ** (after step 11b): the AT32F435 platform
  takes the shared `main.c` (the fault record and reset cause, the bootloader glue, the USB drives, the board switches); the new F4 boards
  link with integ's levers. Budget link, every branch merged (SRAM + CCM, least 55296): miata-ecus 55928 + 6544 = 62472 (+7176),
  proteus-f4 53904 + 6336 = 60240 (+4944), f407-discovery 56000 + 6544, nucleo_f429 56008 + 6544, f429-discovery 56664 + 6544;
  at_start_f435 SRAM 240784, m74_9 241080.

- **Step 10a (drv-io, drv-sens, accel2)**: tune revisions 23 (`tests/tune_fields_rev23.txt`, 57 fields) and 24 (`tests/tune_fields_rev24.txt`, 28 fields), rusEFI's names,
  storage types and limits; the pins are the board's output and input numbers (U16, 0 - 32). **boards**: `i2c1..4_sclPin/sdaPin` 14606 - 14621, `i2c1..4_speed`
  14622 - 14625, `lps25BaroSensorScl/Sda` 14626 - 14629, `i2c1..4_enabled` 14630 - 14633, `hondaKcltGaugeAdder` 14634 (40 of 64 bytes used). **chips**:
  `mc33972_*`, `drv8860_*`, `pca96851_*` 11540 - 11555 (34 of 40). **idle2**: the stepper, 18004 - 18052. **sys**: `ignitionKeyDigitalPin` and its mode, 8104 - 8106. **sens**:
  `adcVcc`, the SENT throttle, `sentInputPins1`, the accelerometer, DAC and MAX3185x pins, 5320 - 5356. **misc**: the K-line, 7976 - 7981. All but `adcVcc`,
  `customSentTpsMin/Max`, the stepper's parking steps and duties, `stepperForceParkingEveryRestart`, `kLinePeriodUs`, `kLineDoHondaSend`, `verboseKLine` and
  `hondaKcltGaugeAdder` are restart fields (74, 273 in all). A whole tune sent while the engine runs is held: every restart field changed takes 77 ranges and 616 of the 768 bytes, the random tune of `tests/test_tune.c` (some fields unchanged, which splits the runs) 88 ranges, so **`CE_HOLD_RANGES` is 96** (`ce_tune` +128 bytes of CCM). Defaults are rusEFI's (200 steps, 3 ms, forced parking, 10400 baud, 300 us, adcVcc 3.0). **Read in
  place**: `ce_extdev` (one object a board instances and the platform points `ce_engine.xd` at) fills the drivers' small settings from the tune at its
  start and refreshes the live ones every pass. It replaces the RAM stand-ins of both branches in `build.sh` (3492 + 1208 bytes): the real object is 4276 bytes; `ce_sensors` grows by 48 (the SENT throttle), `ce_scfg` by 4, `ce_cfg` by 128 inside its cap. **Duplicates unified**: the I2C
  and SPI interfaces are `ce_i2c_bus` and `ce_spi_ops` (drv-sens's `ce_i2c` and `ce_spi` are gone), the accelerometer driver is
  `ce_accelerometer` (`ce_accel` is the acceleration enrichment), the TLE9201 is `ce_tle9201`, the K-line CRC `ce_crc8`, the H-bridge of the stepper is the throttle's
  `ce_dcm`, the pin diagnostics of `ce_gpio.h` are `ce_chipdiag.h`'s. **Channels**: boards 864 - 879 (`egt7`, `egt8`, `value0`, `value1`, `errorRate`,
  `idleStepperTargetPosition`, `extDevState`), chips 774 - 789 (`pca9685Errors`, `mc33972Inputs`, `idleStepperPosition`, `kLineBytes`, `egtChipStates`, `extPinErrors`); `egt1..6` and
  `accelerationLat/Lon/Vert` take the on-board devices' values. **Not wired**: no platform fills in `ce_xd_io` and no board declares
  any of these devices, so nothing runs on a car yet; the smart chips of `ce_chips` and the board's outputs are not registered in the GPIO hub; HIP9011, the external
  ADCs, the MCP4728, the serial flash, the GPS, the WS2812 and the H-bridge GPIO driver are libraries without an owner.
  **Landed on port-integ** (after prep-codec and prep-ram): revisions 23 and 24 follow port-integ's 22 unchanged, `hondaKcltGaugeAdder` has rusEFI's limits
  0 - 100 (the branch had 255). The budget link has the real `ce_extdev` (4276) in place of the stand-in of the same size, and `sa_xd_ccm` (180) is gone:
  the hold's 128 and the sensor layer's 52 are in the link (`tune` 1572, `sens_rt` 8628, `cfg` 18256). Lua heap with every branch merged: miata-ecus
  SRAM 55088 + CCM 6576 = 61664 (+6368), proteus-f4 53072 + 6360 = 59432 (+4136). `ce_xd_start` called again does not stop what it started: the
  platform stops the I2C units, the stepper and the DAC first (`ce_extdev.h`).

- **Step 10b (blt)**: no tune fields and no new revision. rusEFI's CAN ids of TunerStudio over CAN and of the bootloader are compile-time
  (`BOARD_TS_CAN*`, `BOARD_BLT_*`), `widebandOnSecondBus` was declared in step 9b. **The store stays where step 4d put it**: the bootloader's application ends
  at 0x080C0000 (`TUNE_ADDR_A`), both sectors are refused for erase and write (tests/test_blt.c). System command ids: 16 bootloader, 17 wideband update over CAN.

- **Step 10b (blt2)**: no tune fields, no RAM in the F4 firmware (`ce_bltgeom` and `ce_bltflash` are linked by no build yet). The
  bootloader geometry holds the store of each MCU: F4 0x080C0000 (256 KB, also on 2 MB parts), F7 and H7 the last two sectors, AT32 the
  last 128 KB; `ce_bltgeom.c` and the platform's `TUNE_ADDR` have to agree.
- **Step 10b (console)**: tune revision 25 (`tests/tune_fields_rev25.txt`), 18 fields. The misc area has rusEFI's 14 `dyno*` settings and the
  torque table generator's three references (7984 - 8030, 47 bytes), the sys area the BIT
  `rethrowHardFault` (8107 bit 0); 7976 - 7983 and 8104 - 8106 are left for step 10a's fields. `dynoRpmStep`, the gears, the masses and the drag are read in place, the rest at the start. Channels: `hp` 500, `torque`
  502, `sdLoggingState` 485, `errorFlags` 1156, `resetCause` 1157, `bootCount` 1158. RAM: the text log pool (`CE_LOGC_LINES` 32) and the command
  table (`CE_CON_MAX_ACTIONS` 48) are SRAM statics, with the dyno and the fault state 7064 bytes (`conlog` 4928, `con` 808, `dyno` 280, `g_err` 1048;
  planned 6664). Measured: the firmware's Lua heap is 79216 + 3560 bytes, with the stand-ins for the branches still to come 55496 + 2272 (least 55296); the sizes are compile-time defines that the core and the platform must share
  (`CONDEF` in build.sh).
  **Landed on port-integ** (after step 10a): the console's revision 23 is 25 (`tests/tune_fields_rev25.txt`), after 10a's 23 and 24; the
  misc area holds 10a's K-line (7976 - 7981) and the dyno fields (7984 - 8030) side by side, the sys area 10a's key input and
  `rethrowHardFault` (8104 - 8107). The budget link
  has no 10b stand-in left: `conlog`, `con`, `dyno`, `g_err`, `wbc` are linked, `eng` is 24520 (+16), and TunerStudio over CAN, which no board
  turns on yet, is its real objects (`sa_tscan` 1856). Lua heap with every branch merged: miata-ecus SRAM 55088 + CCM 6560 = 61648 (+6352),
  proteus-f4 53072 + 6352 = 59424 (+4128); the firmware itself, without stand-ins, has 82424 + 7720. Two fixes the review of 10b asked for:
  `ce_tscan_serve` runs the session (an answer ISO-TP gave up is dropped with `ce_ts_drop` while the protocol still has pieces of it, so a
  retry sent during the flow-control wait is answered; every frame sent restarts the stall limit
  with `ce_ts_alive`), and the SD writer of a tooth log gives its buffer back when sdLoggerMode becomes MLG and when conditional
  logging pauses it (tests/test_blt.c `test_tscan_session`, tests/test_tslog.c `test_sdlog_tooth_idle`).
- **Step 10c (conn, tsuart, wifi)**: tune revision 26 (`tests/tune_fields_rev26.txt`; revision 23 on its branch), 4 fields of the sys area, rusEFI's names, types and limits, all
  restart fields: `uartConsoleSerialSpeed` 8108, `tunerStudioSerialSpeed` 8112 (U32), `binarySerialTxPin` 8116, `binarySerialRxPin` 8118 (U16, `1 + 16 x port +
  bit`: the controller's own pins; 0 - 144). 8104 - 8107 are left for steps 10a and 10b. No fields for Bluetooth, Ethernet and WiFi: rusEFI takes the first from the
  console and has the others as constants. `alwaysWriteSdCard` and `isSdCardEnabled` (revision 8) are read by the firmware now. Channels: no new bytes, `sdFlags` bit 4
  is rusEFI's `sd_msd`; the SD channels 480 - 484 are published. System command id: 6 the SD card as a USB drive. **RAM**, measured: 1260 bytes of SRAM on every board (the mass storage
  state 816, the virtual drive 300, the USB packet 64, flags), where the plan had 2064 for it; a board with a primary TunerStudio UART (proteus-f4) adds 3736 of SRAM
  (the channel 3220 with its 2048-byte transmit buffer, the DMA ring 512) and 212 of CCM (the Bluetooth setup); a secondary UART is 3732 more. `ce_net` and `ce_winc`
  are in no firmware. The budget link on this step's base: miata-ecus 53496 + 2280 = 55776, +480; **proteus-f4 49760 + 2072 = 51832, 3464 short**, until steps 10a and
  10b replace their stand-ins by less. **Flash**: 134 KB, of which the .ini is 125 KB.
  **Landed on port-integ** (after step 10b): the UART fields' revision 23 is 26 (`tests/tune_fields_rev26.txt`), after 10a's 23 and 24 and 10b's 25;
  the sys area holds 10a's key input and 10b's `rethrowHardFault` (8104 - 8107) next to them. System commands: 5 Lua, 6 the SD card as a USB drive, 16 and 17
  the bootloader and the wideband update over CAN, 18 kept for hwmisc, 19 the torque table. The budget link has no stand-in of 10c left: `msc`, `rdisk`,
  and on proteus-f4 `c1`, `dma1` and `bt1` are linked; with TunerStudio responses in pieces (lever 3) a UART channel is 1504 bytes, not 3220. Lua heap
  with every branch merged: miata-ecus SRAM 55088 + CCM 6568 = 61656 (+6360), proteus-f4 53064 + 6352 = 59416 (+4120); the firmware itself, without
  stand-ins, has 81176 + 7712 (miata-ecus) and 79160 + 7496 (proteus-f4). Flash: miata-ecus 646032 bytes of text (503000 before), proteus-f4 623192
  (475984). Two fixes the review of 10c asked for, in `ce_tslink` (Ethernet and WiFi): a new client, or none, drops what is left of the old client's
  response (`ce_ts_drop`), and the protocol is ticked also while a piece waits, so a client that takes nothing for 1 s loses the rest of its answer
  as on the other channels, while every byte a connection takes restarts that wait (`ce_ts_alive`), so a slow client gets all of it (tests/test_net.c
  `net_tslink`). A pending Bluetooth setup waits for the end of a long response on its channel.

- **Step 10d (boards, boards2)**: tune revision 27 (`tests/tune_fields_rev27.txt`; revision 23 on its branch), 7 BITs in the boards area, byte 14636 bits 0 - 6: rusEFI's alphaX Silver switches
  `boardUseTempPullUp`, `boardSelTachPullUp`, `boardEnHall1PullUp`, `boardEnHall2PullUp`, `boardEnHall34PullUp` (Silver), `boardEnHall3PullUp`, `boardEnHall4PullUp`
  (rev A); the alphaX 2chan, 4chan and 8chan rev A use `boardUseTempPullUp` too (PG5), the alphaX 8chan (MM176) on PA8; live, not restart fields:
  the platform drives the pins (`BOARD_CONTROLS`) when a checked tune is taken over, and a year preset gives them (and the chips area) the
  board's values again (`ce_cfg_preset_board`). Page 1 gets no field. The engine presets
  (`ce_etype`, rusEFI's engine types) write the fields of pages 2 and 4 too (`ce_etype_p2.c`). **The smart chips are real** on the four boards that have them
  (`src/plat/stm32f4/chips.c`), so `sa_chips` left the budget link: a board without chips has no object.
  **Landed on port-integ** (after step 10c): the switches' revision 23 is 27, after 10a's 23 and 24, 10b's 25 and 10c's 26; byte 14636 sits
  after 10a's I2C bits (14630 - 14633) and `hondaKcltGaugeAdder` (14634). The engine presets set the fields of steps 10a - 10c where rusEFI's preset
  functions do (read from rusEFI's source, the harness run of the branch predates them): `dynoCarCarMassKg` (the Miata NA 950, NB 1070, M111 1250),
  the GM Ecotec 3 SENT throttle (`sentEtbType` GM type 1 on `EtbSentInput` 1: LCV, LTG, small block gen 5), `useStepperIdle` (Dodge Ram, GM small
  block with `stepper_dc_use_two_wires` off), `idleStepperReactionTime` 10 ms (Subaru EG33), `rethrowHardFault` (Hyundai PB). The boards set
  rusEFI's `adcVcc` 3.3 V where their configuration does (`setHellenAnalogDividers`, Proteus, microRusEFI; the Honda K, alphaX 8chan and Silver
  boards and the Frankenso keep rusEFI's 3.0), the uaEFI the secondary TunerStudio UART on D5 / D6 (`setHellenUart2`), the Honda K its K-line
  (on, 9600 baud). Pins of the drivers (`lps25BaroSensor*`, the accelerometer and MAX3185x chip selects, the stepper's pins) stay unset: they are the
  board's output and input numbers in cefi and no board has those devices on its list yet. Two build fixes the two steps needed together: a
  board without an SD card slot (the Frankenso, the legacy microRusEFI) links the USB drive's `hw_sd_blocks` (step 10c) as 0, and `uart2check`
  skips `src/boards/shared` as `all_boards` does.
  Every F4 board at the landing of step 10d (`./build.sh boards`; SRAM and CCM in bytes; the firmware's own Lua heap, and the budget link's with
  every stand-in, against `CE_LUA_HEAP_MIN` 55296):

  | Board | text | bss | SRAM statics | CCM used | Lua heap SRAM + CCM | budget link SRAM + CCM | over 55296 |
  |---|---:|---:|---:|---:|---:|---:|---:|
  | alphax-silver | 653208 | 92212 | 34404 | 57824 | 80536 + 7712 = 88248 | 55304 + 6568 = 61872 | +6576 |
  | alphax-silver-reva | 652576 | 92012 | 34204 | 57824 | 80736 + 7712 = 88448 | 55504 + 6568 = 62072 | +6776 |
  | frankenso-na6 | 647680 | 91488 | 33680 | 57824 | 81264 + 7712 = 88976 | 56024 + 6568 = 62592 | +7296 |
  | hellen-112-17 | 649544 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-alphax-2chan | 649552 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-alphax-4chan | 649576 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-alphax-8chan | 649696 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-alphax-8chan-reva | 649640 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-gm-e67 | 649696 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-honda-k | 649648 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-miata-na6 | 649776 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-miata-na96 | 649768 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-miata-nb1 | 649792 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-miata-nb2 | 649920 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen-small-can-board | 648960 | 91564 | 33756 | 57824 | 81184 + 7712 = 88896 | 55952 + 6568 = 62520 | +7224 |
  | hellen121nissan | 649536 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen121vag | 649624 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen128 | 649568 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen154hyundai | 649592 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | hellen88bmw | 649528 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | miata-ecus | 676464 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | microrusefi-f4 | 653856 | 92068 | 34260 | 57824 | 80680 + 7712 = 88392 | 55448 + 6568 = 62016 | +6720 |
  | microrusefi-legacy-f4 | 652192 | 91992 | 34184 | 57824 | 80760 + 7712 = 88472 | 55520 + 6568 = 62088 | +6792 |
  | proteus-f4 | 653688 | 93808 | 35784 | 58040 | 79160 + 7496 = 86656 | 53920 + 6352 = 60272 | +4976 |
  | proteus-f4-vr | 653688 | 93808 | 35784 | 58040 | 79160 + 7496 = 86656 | 53920 + 6352 = 60272 | +4976 |
  | uaefi | 649520 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |
  | uaefi121 | 649472 | 91572 | 33764 | 57824 | 81176 + 7712 = 88888 | 55944 + 6568 = 62512 | +7216 |

  The boards with smart chips pay for them in SRAM (alphaX Silver 640, rev A 440, microRusEFI 496); the legacy microRusEFI and the Frankenso
  have no SD card slot (80 bytes less). proteus-f4-vr is proteus-f4 with the VR inputs (the same header, the TunerStudio UART included).

- **Sensors and the instant rpm (CAN-fed sensors, spin-up)**: tune revision 29 (`tests/tune_fields_rev29.txt`; revision 23 on its branch), two bits in the misc area, rusEFI's names, labels
  and defaults: `isFasterEngineSpinUpEnabled` (byte 7982, bit 0, on) and `alwaysInstantRpm` (bit 1, off). Both are live: the slow loop hands them to the trigger
  interrupt (`ce_spinup_tune`). Channel `spinningUp` (511, U08; `instantRpm` 496 and `instantRpmRange` 498 as before). **One feed of the instant rpm**: `ce_spinup` in
  `ce_trigrf_edge`. **The first speed after a stop** makes the interrupt's targets cranking ones at that tooth (`first_speed`: squirt, advance, dwell), for every
  decoder; while spinning up the engine is cranking at any speed (rusEFI `isCranking`). **Individual coils without the engine phase** (no cam, or not seen yet) fire
  both coils of a wasted pair (rusEFI's isTwoWireWasted); before, only the first of each pair did, so half of the cylinders had no spark until the cam was seen.
  **One receiver for the CAN widebands and the AEM EGT kit**: `ce_rcan` (in `ce_canio`) reads the tune in place and owns both controllers' frames and their
  registry sensors (Lambda1 / 2 and EGT1..6, and the samples of SmoothedLambda1 / 2); the copies in `ce_can`, `ce_cdev` and the sensor branch are deleted. With `consumeObdSensors` the
  board's Rpm, Clt, Iat and Tps1 are not registered, so the OBD ones take their places. On the branch `CE_HOLD_RANGES` went to 96 as well (the 201
  restart fields of its base are 56 runs, and the page transfer test needed 81 of the 80); port-integ has had 96 since step 10a.
  **Landed on port-integ** (after step 11c): the two bits' revision 23 is **29**, after 10a's 23 and 24, 10b's 25, 10c's 26, 10d's 27 and 11a's 28; byte 7982 is
  free between 10a's `kLineBaudRate` (7980 - 7981) and 10b's `dynoSaeBaro` (7984). On the branch `spinningUp` was at 504, which step 11c gives
  `rtcUnixEpochTime` (504 - 507, after 10b's `hp` and `torque` 500 - 503, `internalVref` 508, `internalMcuTemperature` 510), so it moved to **511**, the last
  byte of the misc channels (496 - 511 now full). The SENT throttle and the SENT GM fuel pressure hooks of the sensor layer are one copy (`ce_sensors_sent_tps`,
  `ce_sensors_sent_fuel`, fed by `ce_extdev`, step 10a); the CAN EGT kit (`ce_aem_egt`, in the registry since this step) and the MAX3185x converters of
  `ce_extdev` share EGT1..6 as rusEFI's initEgt does: whichever registers first keeps the slot, `ce_extdev` skips a slot already taken.
  RAM: `canio` 4548 (+420), `eng` 24584; budget link, every branch merged (least 55296): miata-ecus 55504 + 6496 = 62000 (+6704), proteus-f4
  53488 + 6288 = 59776 (+4480); the firmware itself 80744 + 7640 (miata-ecus) and 78720 + 7424 (proteus-f4); text 686536 and 663768.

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
- A rusEFI field's `.ini` line is the guide: its type and scale are the field's, its `bits` members are
  BITs, its `bits` lists are lists. A table of rusEFI's is read with the `ce_tab` helpers, in place.
- Tests: add checks in a `tests/test_<area>.c` (register it in `tests/main.c` and `tests/t.h`).
  `tests/test_page2.c` already checks that every field is inside its area and nothing overlaps.
- Nothing else: no change to storage, the TunerStudio protocol or `main.c`.

A field added in free space needs no layout bump, **but a revision**: add 1 to `CE_TUNE_REV`
(ce_cfg.h), tag the new fields in the area's `CE_P2_<AREA>_SINCE(X)` (a BIT row carries its own
revision), and add the field names to a new `tests/tune_fields_rev<N>.txt`. An older stored page then
loads with the new fields at their factory defaults (set in `ce_p2_<area>_defaults`), not 0; the field
may use only bytes no earlier layout assigned. A field whose range or meaning changes gets a migrate hook
and a revision, and is listed in "Step 4d" as a downgrade hazard. Booleans are BITs
(`CE_P2_<AREA>_BITS`, row `X(name, byte, bit, "off", "on", since)`; the test lint refuses a two-option
U08). **Bump `CE_CFG2_LAYOUT`** only when a page-2 field moves; a stored page 2 of another layout is
replaced by the factory page 2 (page 1 is kept).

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
returns the whole block, in pieces (`ce_ts_more`), so no buffer depends on its size: a bigger block
needs `CE_OCH_SIZE` and the signature changed.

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
| System (revision stamp, layout; 8064 - 8091 retired) | `ce_p2_sys` | 8064 - 8191 | 128 | none | 0 |
| Electronic throttle (2 throttles, pedal map, PID, bias tables, throttle model; the sensor calibration is the sens area's) | `ce_p2_etb` | 8192 - 10239 | 2048 | 512 - 607 and 1456 - 1535 | 96 + 80 |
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
| Spare (headroom, unassigned; budget 200) | `ce_p2_spare` | 19456 - 20479 | 1024 | none | 0 |
| Blend tables (rusEFI's 14 `blend_table_s`, 188 bytes each, 2604 declared) | `ce_p2_blend` | 20480 - 23295 | 2816 | none | 0 |
| Transient fuel (accel enrichment, wall wetting) | `ce_p2_accel` | 23296 - 24319 | 1024 | none | 0 |
| Actuators (fans, A/C, fuel pump, alternator, tach, GPPWM, aux) | `ce_p2_act` | 24320 - 25343 | 1024 | none | 0 |
| Transmission control | `ce_p2_tcu` | 25344 - 26111 | 768 | none | 0 |
| Trigger I/O (emulator, VR, comparator, scope) | `ce_p2_trigio` | 26112 - 26367 | 256 | none | 0 |
| Reserve (the next append) | `ce_p2_spare2` | 26368 - 26623 | 256 | none | 0 |

The Sensors area uses page-2 bytes 4352 - 5158 (207 fields, 4352 - 4991 the sensor layer and 4992 - 5158 MAP averaging and the gear detector; the rest of its 1024 is free) and output channels 336 - 406. Its fields carry rusEFI's names (`clt_tempC_1`, `oilPressure_v1`, `tpsMax`, ...), scaled integers where rusEFI has floats; `sens_en` (offset 4352) switches the whole layer on, `sens_use_*` let it replace the engine's own readings.

Output channel bytes 1024 - 1535 are the areas' extension ranges (`CE_P2_<AREA>_OCH2_OFF`): knock 1024 - 1087, ign2 1088 - 1103, prot 1104 - 1135, sys 1136 - 1159, ign 1160 - 1239, idle 1240 - 1287, boost 1288 - 1359, vvt 1360 - 1423, accel 1424 - 1455, etb 1456 - 1535 (throttle 2 and the throttle model: 1456 - 1519). Bytes 992 - 1023 hold trigio's channels (992 - 1006). The areas for which the sizes were estimated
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


`ce_p2_sys` holds `tune2_layout` (8190, never moves) and `tune2_rev` (8188). The `demo_*` fields that
were at 8064 - 8091 are deleted (step 4d); stored tunes keep their values in those bytes, so **8064 - 8091
stay unused for good** (an older firmware reads them as the old fields). The
area table lives in `ce_cfg2.c` (`ce_p2_areas`) and is what the `.ini` generator and the tests
use. If an area runs out, give it the `spare` bytes (shrink `ce_p2_spare`, extend the area into
them only if they are adjacent, otherwise add a `<area>2` area as `ign2` / `idle2` / `boost2`
do), or grow `CE_PAGE2_SIZE` and put the new bytes at the end of the page (do not move another
area's range). Adding an area: copy a `ce_p2_<area>.[ch]` skeleton, add it to `ce_cfg2.h` (the
include, the lists of every kind: scalars, arrays, bits, restart, restart bits, since, F, och; `CE_P2_NAREAS`) and
`ce_cfg2.c` (the field-range macros, `ce_p2_areas`, defaults, check, och).

## Platform ports (F7, H7, others)

A platform gives the core: `board_ram.h` (`CE_RAM_CPU`, `CE_RAM_DMA`), the page hooks of `ce_ts`
(`page_read`, `page_write`, `burn`) over `ce_tune`, a `hw_tune_map` / `hw_tune_save` pair over
`ce_store2_*` (two sectors, or the one sector's `ce_store_save` where the flash has only one that
can be spared), the big buffer's placement, and a linker script with the heap regions and
`ce_stack_min`. The F7, H7 and AT32 have far more RAM: page 3 is resident there (`static char
page3[CE_PAGE3_SIZE]`, rusEFI's per-board size), the tune's cap (`CE_PLAT_CFG_RAM_MAX` in `board_ram.h`) is 24576, `ce_stack_min` 16384,
the console has 64 lines, and the Lua heap is the leftover (over 300 KB on the F767 and H743; the
H7's records are padded to 32 bytes for its 256-bit flash words). Their CPU RAM is the DTCM and
their DMA RAM a non-cacheable SRAM (MPU), as in rusEFI. The F7 port (`src/plat/stm32f7`) leaves the data
cache off instead, so its SRAM needs no such region. On the H7 (`src/plat/stm32h7`) the stack is at the top
of the DTCM (as ChibiOS has it), so the margin and the guard (`__stack_guard`) are below it there, above Lua
heap region 1; `.data`, `.bss` and region 0 are in the AXI SRAM; the big buffer is in the DMA window. A flash
programmed in words wider than 32 bits sets `ce_store2_map.fw` and gives `ce_store2_io.fword`. The heap a board must have (`ce_lua_heap_min`) grows with
its script: 55296 bytes for the 8192-byte page, 4.77 bytes more for each byte above it (245180 for the Proteus F7's 48000).
On the H7 boards the leftover is AXI 458240 + DTCM 46432 bytes on the Proteus H7 (least allowed 80615, for its bigger script page),
AXI 464296 / 463568 on Atlas / Hellen81 and AXI 266960 on the H723 uaEFI (SRAM1/2 only), each with DTCM 46432 (least 55296).
Behind the bootloader the H7's 64 no-init bytes move from the DTCM to the start of the AXI SRAM (`.data` after them).

The AT32F435 (`src/plat/at32f435`, step 11c) has one 384 KB SRAM (rusEFI's `AT32F435ZMxx.ld`) and no cache, so
`CE_RAM_CPU` and `CE_RAM_DMA` are both plain `.bss` and the Lua heap is one region (behind the bootloader a second one: the
`.noinit` fault record is moved to 0x20020000, above the bootloader's RAM, and the SRAM between `.bss` and it is region 1); `ce_stack_min` 16384, margin 4096,
`CE_PLAT_CFG_RAM_MAX` 24576. Its tune store is two 128 KB sectors at the end of the flash (rusEFI's MFS bank size).
Both its boards have rusEFI's default script size, so page 3 is the 8 KB one; it is edited in the big buffer, as on
the F405, until the shared main has the F7's and H7's resident page 3 (`CE_PAGE3_RESIDENT` in `board_ram.h`). Measured (`at_start_f435`) on the
branch: text 455668, data 24, bss 94928, Lua heap 239720 with every branch merged; at the landing of step 11c (after the F7 and H7, on the shared
main): text 654156, data 28, bss 100424, Lua heap with every branch merged 240784 (`m74_9` 241080); behind the bootloader 240752 + region 1 0.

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
  block (`p4096+1268+8192+26624 och1536`: the sizes of the pages in the `.ini`'s order); change it with
  them (a test checks), so TunerStudio sees a mismatch instead of reading page ids an old firmware does not know.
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
  `"\x00\x00"` is 0x0000 (page 1), 0x0300 the second tables, 0x0400 the Lua script and 0x0500
  settings page 2 (`CE_TS_PAGE_ID(internal index)`; 0x0100 and 0x0200 are rusEFI's scatter and LTFT pages,
  not here yet). Offsets restart in each page; any other id answers "out of range". The `.ini` declares
  `nPages = 4`, per-page sizes, the identifiers and the per-page commands, from `ce_pagetab.c`. TunerStudio burns each
  page it changed with its own `B`. `R` and `C` go through the `page_read` / `page_write` hooks
  (the tune is not in RAM as bytes); `k` (CRC of a range) is worked on 256 bytes per `ce_ts_tick`
  and answered when done, so a 20 KB page takes about 80 ms and no main-loop pass is long.
  Bytes of a page that no field covers are not kept: they read back as zero (rusEFI keeps them). `tests/tools/tsid_check.c` (run by `msq2cefi_test.sh`) reads
  the identifiers from `ini/cefi.ini` and drives R, C, k and B with them on all three pages.
  Page 3 changes do not touch `ce_cfg` (the Lua port reads the text from the flash record, or from the big buffer once edited).
- Adding a page: a row of `ce_page_table` with its size (the `.ini`, the signature and the `.msq` follow),
  a `CE_PG_*` index and its record magic (`CE_STORE_MAGIC<n>`; ids 5 .. 8 are kept by compaction without
  being offered), and the hooks of the platform; `ce_store2_save` and `ce_ts` are generic.

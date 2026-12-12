# rusEFI parity: every rusEFI feature and where cefi stands

The plan for turning cefi into a full rusEFI replacement ([PORTING.md](PORTING.md) has the
rules). Compared: rusEFI master at **4185dc5 (2026-12-08)** against cefi on 2026-12-08
(after the float support and the heater fix). Each row names the rusEFI files with their
line counts, cefi's status judged from its source, and what is missing.

**Keeping it current:** a port changes its rows' status in the same commit (step 5 of
"Each port" in PORTING.md). The counts in "Totals per area" are as of the date above,
updated the same day for the trigger, cam/VVT, capture and fuel ports ("Ported
(library)" rows, if any, are shown in brackets in the Missing column and not counted
in its number).

## How to read this

- Paths are relative to `rusefi/firmware/` unless they start with `../`. The number after a path is `wc -l` of that file; for a directory it is the sum over its .c/.cpp/.h/.hpp/.S/.mk/.txt/.lua/.ld/.yaml/.env/.ini/.dbc/.md files.
- Status is for cefi, judged from its source (src/core, src/plat, tools), not only docs/FEATURES.md: **Done**, **Partial** (the note says what is missing), **Ported (library)** (rusEFI's code translated and checked against rusEFI's own output, but not yet wired into the running engine), **Missing**, **N/A** (not applicable to the cefi boards so far, or test/placeholder only in rusEFI).
- Several rows can cite the same file (for example fuel_math.cpp). Area totals count each file once per area; the grand total counts each file once overall.
- Empty submodules in the checkout compared, so not counted anywhere: ChibiOS, ChibiOS-Contrib, firmware/libfirmware (PID, interpolation, PT2001 GDI driver code), ext/lua, luaaa, ext/openblt, wideband_firmware. The real porting work for GDI and Lua is larger than the line counts show.

## Docs that disagreed with the source

Found while making this inventory and fixed with it: FEATURES.md now lists the three table
trigger shapes and notes that rusEFI has no narrowband closed loop either; ROADMAP.md has
the trigger count (104) and the GPL licence. Still open: msq2cefi does not map rusEFI's
trigger types to the three table shapes; only knockRet1..4 are output channels, so
cylinders 5-12 cannot be logged.

## Integration step 6 (port-integ): tslog, trigio, twostroke, enginetests

What changed in cefi's behaviour or status when these four ports were merged into the one tune (details in
docs/TUNE_LAYOUT.md, "Step 6"):

- **Logging and TunerStudio** (tslog): see Serial rows 2 and 3 and Logging row 7 above. The SD log options and
  the engine sniffer threshold are page-2 fields (`sdLoggerMode`, `sdCardLogFrequency` 50 Hz default, the
  `sdLog*` conditions, `engineSnifferRpmThreshold`); the factory `sdLoggerMode` is Full MLG (rusEFI: Off), the
  existing `sd_log` page-1 switch still gates the log. The scatter page is wire id 0x0100 as rusEFI's.
- **Trigger inputs and outputs** (trigio): cam inputs 2-4 need `PIN_CAM2..4` on the board; a connected cam input
  needs a VVT mode; `VVT_MAP_V_TWIN` can be selected on the first cam position (the MAP is the slow loop's,
  not a per-edge sample); the emulator, the comparator and ADC VR inputs, the VR threshold PWM, the trigger
  scope, the engine sniffer and the logic analyzer are libraries with host tests (rusEFI's own) and their
  settings are tune fields; the platform timer and pin glue and the console commands are still to do.
- **Two-stroke** (twostroke): `twoStroke` (a restart bit) runs the 360-degree cycle; `allow_no_sync` (cefi's
  opt-in) runs the shapes without a single sync tooth (Mazda SOHC 4, Toyota 3 tooth, 2JZ simulation: rows 8, 18
  and 26 of the trigger table are Partial now: they run, positions guessed as in rusEFI). Arctic Cat needs
  `twoStroke` (rusEFI takes the mode from the shape). A two-stroke refuses cam inputs, wasted spark, batch and
  simultaneous injection. Cranking fuel is per squirt, and a two-stroke squirts once per turn.
- **Engine tests** (enginetests): the key-on prime follows rusEFI (Engine cycle row 16); the noiseless decoder
  (`useNoiselessTriggerDecoder`), kick-start cranking and the trigger gap override are tune bits and fields,
  copied into the engine at start (restart fields); `primingDelay` is read live. The trigger check applies the
  gap override too (it is part of the check's answer cache key): a tune whose override makes the shape unsyncable
  is refused instead of starting with the decoder off.
- **Big buffer** (review fix): the firmware registers a stop function: a tooth or composite log that holds the
  big buffer is stopped for the trigger check (engine stopped) and started again in the same mode afterwards, so
  a restart edit applies while a log is open; a buffer a reader (the SD writer) still holds is never reused
  (the check waits). rusEFI has no such block. The USB driver sends from the TunerStudio transmit buffer in place.

## Triggers (trigger_type_e, every TT_ value)

Source of the list: `enum class trigger_type_e` in firmware/controllers/algo/engine_types.h. It has **105 enumerators** (TT_TOOTHED_WHEEL = 0 .. TT_UNUSED = 104). The decoder function is the one `TriggerWaveform::initializeTriggerWaveform()` (controllers/trigger/decoders/trigger_structure.cpp) calls for that value, following case fall-through. The line count is the whole decoder file. "yaml" = the shape is also exported as data in firmware/config/triggers.yaml (97 entries, generated by bin/triggers_to_yaml.py from the unit-test trigger dump; it predates TT_GM_LT1_OPTISPARK_8, TT_SUZUKI_36_2_2, TT_NISSAN_VK56DE(_CAM), TT_BMW_VANOS_RELUCTOR and still names 96 "TT_UNUSED_96").

**Port status (2026-12-08):** every shape is translated (src/core/ce_tw.c, ce_tws_*.c, decoder ce_tdec.c) and `./build.sh test` checks types 1-103 byte for byte against the triggers.txt rusEFI's own test_all_triggers writes at 4185dc5. The engine runs them through ce_trigrf.c (trigger_type = rusEFI, trig_rusefi = the type number, custom tooth counts for TT_TOOTHED_WHEEL), with rusEFI's cam side (ce_tcam.c) for engine phase and VVT on cam input 1: 100 of the 104 types are accepted (14 of them only with a cam, 14 only without one because they use both inputs); the three shapes with no single sync tooth need `allow_no_sync` and the two-stroke shape needs `twoStroke` (step 6); nothing is refused outright. tests/test_trigrf.c runs the whole engine on every accepted shape and checks every spark and injection angle; tests/captures_test.sh replays 53 real-engine captures from rusEFI.

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | 0 `TT_TOOTHED_WHEEL` | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `initializeSkippedToothTrigger()`; not in yaml; cefi CE_TRIG_WHEEL (ce_trig.c) decodes N-M on crank or cam with N 3..120 and M 1..3 (+ optional one-tooth cam); rusEFI also accepts M = 0 and 1-2 tooth wheels; runs on the engine as trig_rusefi = 0 with rusEFI's shape and decoder; real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 2 | 1 `TT_FORD_ASPIRE` "Ford Aspire" | `controllers/trigger/decoders/trigger_mitsubishi.cpp` (213) | Done | decoder `configureFordAspireTriggerWaveform()`; yaml; runs on the engine as trig_rusefi = 1 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 3 | 2 `TT_DODGE_NEON_1995` "Dodge Neon 1995" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `configureNeon1995TriggerWaveformOnlyCrank()`; yaml; runs on the engine as trig_rusefi = 2 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 4 | 3 `TT_MAZDA_MIATA_NA` "Miata NA" | `controllers/trigger/decoders/trigger_mazda.cpp` (201) | Done | decoder `initializeMazdaMiataNaShape()`; yaml; CE_TRIG_NA_CAS; imported by msq2cefi; runs on the engine as trig_rusefi = 3 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input; real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 5 | 4 `TT_VVT_FORD_COYOTE` | `controllers/trigger/decoders/trigger_ford.cpp` (74) | Done | decoder `configureFordCoyote()`; yaml; runs on the engine as trig_rusefi = 4 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 6 | 5 `TT_GM_7X` "GM 7x" | `controllers/trigger/decoders/trigger_gm.cpp` (180) | Done | decoder `configureGmTriggerWaveform()`; yaml; runs on the engine as trig_rusefi = 5 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 7 | 6 `TT_DAIHATSU_3_CYL` "Daihatsu 3 cylinder" | `controllers/trigger/decoders/trigger_misc.cpp` (175) | Done | decoder `configureDaihatsu3cyl()`; yaml; runs on the engine as trig_rusefi = 6 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 8 | 7 `TT_MAZDA_SOHC_4` "Mazda SOHC 4" | `controllers/trigger/decoders/trigger_mazda.cpp` (201) | Partial | decoder `configureMazdaProtegeSOHC()`; yaml; shape and decoder ported (identical to rusEFI) and the engine runs it with the `allow_no_sync` opt-in (step 6, twostroke: positions guessed as in rusEFI; without the opt-in the check refuses it, rusEFI always runs it) |
| 9 | 8 `TT_TOOTHED_WHEEL_60_2` "60/2" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `initializeSkippedToothTrigger()`; yaml; CE_TRIG_WHEEL 60-2; imported by msq2cefi; runs on the engine as trig_rusefi = 8 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 10 | 9 `TT_TOOTHED_WHEEL_36_1` "36/1" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `initializeSkippedToothTrigger()`; yaml; CE_TRIG_WHEEL 36-1; imported by msq2cefi; runs on the engine as trig_rusefi = 9 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 11 | 10 `TT_MERCEDES_2_SEGMENT` "Mercedes 2 Segment" | `controllers/trigger/decoders/trigger_mercedes.cpp` (18) | Done | decoder `setMercedesTwoSegment()`; yaml; runs on the engine as trig_rusefi = 10 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 12 | 11 `TT_NARROW_SINGLE_TOOTH` "Narrow Single Tooth" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `initializeSkippedToothTrigger()`; yaml; as TT_HALF_MOON: one-tooth cam for phase only; runs on the engine as trig_rusefi = 11 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 13 | 12 `TT_SUBARU_EZ30` "EZ30" | `controllers/trigger/decoders/trigger_subaru.cpp` (406) | Done | decoder `initializeSubaruEZ30()`; yaml; runs on the engine as trig_rusefi = 12 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 14 | 13 `TT_VVT_MAZDA_SKYACTIV` | `controllers/trigger/decoders/trigger_mazda.cpp` (201) | Done | decoder `initializeMazdaSkyactivCam()`; yaml; runs on the engine as trig_rusefi = 13 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 15 | 14 `TT_DODGE_NEON_2003_CAM` "Dodge Neon 2003 Cam" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `configureNeon2003TriggerWaveformCam()`; yaml; runs on the engine as trig_rusefi = 14 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 16 | 15 `TT_MAZDA_DOHC_1_4` "Mazda DOHC 1+4" | `controllers/trigger/decoders/trigger_mazda.cpp` (201) | Done | decoder `configureMazdaProtegeLx()`; yaml; runs on the engine as trig_rusefi = 15 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 17 | 16 `TT_ONE_PLUS_ONE` "1+1" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | N/A | decoder `configureOnePlusOne()`; yaml; enum comment: "used only by unit tests"; runs on the engine as trig_rusefi = 16 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 18 | 17 `TT_VVT_TOYOTA_3_TOOTH` | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Partial | decoder `initializeSkippedToothTrigger()`; yaml; shape and decoder ported (identical to rusEFI) and the engine runs it with the `allow_no_sync` opt-in (step 6, twostroke: positions guessed as in rusEFI; without the opt-in the check refuses it, rusEFI always runs it) |
| 19 | 18 `TT_HALF_MOON` "Half Moon" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `initializeSkippedToothTrigger()`; yaml; cefi uses a one-tooth cam only as the phase input of a crank wheel (trig_cam); not as a primary trigger; runs on the engine as trig_rusefi = 18 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 20 | 19 `TT_DODGE_RAM` "Dodge Ram 1+16" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `initDodgeRam()`; yaml; runs on the engine as trig_rusefi = 19 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 21 | 20 `TT_60_2_WRONG_POLARITY` "60/2 Wrong Polarity" | `controllers/trigger/decoders/trigger_vw.cpp` (47) | Done | decoder `setVwConfiguration()`; yaml; 60-2 + trigger_invert covers the polarity; rusEFI shape (setVwConfiguration) also moves the last tooth by 12 deg, not modelled; runs on the engine as trig_rusefi = 20 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 22 | 21 `TT_BENELLI_TRE` "Benelli Tre" | `controllers/trigger/decoders/trigger_misc.cpp` (175) | Done | decoder `configureBenelli()`; yaml; runs on the engine as trig_rusefi = 21 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 23 | 22 `TT_DODGE_STRATUS` "Dodge Stratus" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `configureDodgeStratusTriggerWaveform()`; yaml; runs on the engine as trig_rusefi = 22 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 24 | 23 `TT_36_2_2_2` "36/2/2/2" | `controllers/trigger/decoders/trigger_subaru.cpp` (406) | Done | decoder `initialize36_2_2_2()`; yaml; table shape "Subaru 36-2-2-2" (ce_trigtab.c); msq2cefi does not map it yet; runs on the engine as trig_rusefi = 23 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 25 | 24 `TT_NISSAN_SR20VE` "Nissan Primavera" | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanSR20VE_4()`; yaml; runs on the engine as trig_rusefi = 24 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 26 | 25 `TT_2JZ_3_34_SIMULATION_ONLY` | `controllers/trigger/decoders/trigger_toyota.cpp` (93) | N/A | decoder `initialize2jzGE3_34_simulation_shape()`; yaml; simulation-only shape per its name; shape and decoder ported (identical to rusEFI) and the engine runs it with the `allow_no_sync` opt-in (step 6, twostroke: positions guessed as in rusEFI; without the opt-in the check refuses it, rusEFI always runs it) |
| 27 | 26 `TT_ROVER_K` "Rover K" | `controllers/trigger/decoders/trigger_rover.cpp` (58) | Done | decoder `initializeRoverK()`; yaml; runs on the engine as trig_rusefi = 26 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 28 | 27 `TT_GM_24x_5` "GM 24x 5" | `controllers/trigger/decoders/trigger_gm.cpp` (180) | Done | decoder `initGmLS24_5deg()`; yaml; runs on the engine as trig_rusefi = 27 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 29 | 28 `TT_HONDA_CBR_600` "Honda CBR 600 Cam" | `controllers/trigger/decoders/trigger_honda.cpp` (108) | Done | decoder `configureHondaCbr600()`; yaml; runs on the engine as trig_rusefi = 28 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 30 | 29 `TT_NISSAN_K11` "Nissan K11" | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanK11()`; yaml; runs on the engine as trig_rusefi = 29 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 31 | 30 `TT_CHRYSLER_NGC_36_2_2` "Chrysler NGC 36/2/2" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `configureChryslerNGC_36_2_2()`; yaml; enum comment suspects it broken, TT_JEEP_EVD_36_2_2 "potentially better"; runs on the engine as trig_rusefi = 30 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 32 | 31 `TT_3_1_CAM` "3/1 Skipped" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `configure3_1_cam()`; yaml; runs on the engine as trig_rusefi = 31 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 33 | 32 `TT_DODGE_NEON_2003_CRANK` "Dodge Neon 2003 Crank" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `configureNeon2003TriggerWaveformCrank()`; yaml; runs on the engine as trig_rusefi = 32 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 34 | 33 `TT_MIATA_VVT` "Miata NB" | `controllers/trigger/decoders/trigger_mazda.cpp` (201) | Done | decoder `initializeMazdaMiataNb2Crank()`; yaml; CE_TRIG_NB crank (4 teeth 70/110); runs on the engine as trig_rusefi = 33 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn; real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 35 | 34 `TT_MITSU_4G63_CAM` | `controllers/trigger/decoders/trigger_mitsubishi.cpp` (213) | Done | decoder `initializeMitsubishi4g63Cam()`; yaml; runs on the engine as trig_rusefi = 34 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 36 | 35 `TT_MAZDA_MIATA_VVT_TEST` | `controllers/trigger/decoders/trigger_mazda.cpp` (201) | N/A | decoder `initializeMazdaMiataVVtTestShape()`; yaml; test shape (NB with shifted cam) for VVT development; runs on the engine as trig_rusefi = 35 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 37 | 36 `TT_SUBARU_7_6` "Subaru 7/6" | `controllers/trigger/decoders/trigger_subaru.cpp` (406) | Done | decoder `initializeSubaru7_6()`; yaml; table shape "Subaru 6/7"; msq2cefi does not map it yet; runs on the engine as trig_rusefi = 36 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input; real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 38 | 37 `TT_JEEP_18_2_2_2` "18/2/2/2" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `initJeep18_2_2_2()`; yaml; runs on the engine as trig_rusefi = 37 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 39 | 38 `TT_12_TOOTH_CRANK` "12 Crank/24 Cam" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `configure12ToothCrank()`; yaml; runs on the engine as trig_rusefi = 38 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn; real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 40 | 39 `TT_FORD_TFI_PIP_6` "Ford PIP6" | `controllers/trigger/decoders/trigger_ford.cpp` (74) | Done | decoder `configureFordPip6()`; yaml; runs on the engine as trig_rusefi = 39 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 41 | 40 `TT_JEEP_4_CYL` "Jeep XJ 4 cylinder" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `initJeep_XJ_4cyl_2500()`; yaml; runs on the engine as trig_rusefi = 40 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 42 | 41 `TT_FIAT_IAW_P8` "Fiat IAW P8" | `controllers/trigger/decoders/trigger_misc.cpp` (175) | Done | decoder `configureFiatIAQ_P8()`; yaml; runs on the engine as trig_rusefi = 41 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 43 | 42 `TT_FORD_ST170` "Mazda Z5" | `controllers/trigger/decoders/trigger_ford.cpp` (74) | Done | decoder `configureFordST170()`; yaml; runs on the engine as trig_rusefi = 42 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 44 | 43 `TT_VVT_MIATA_NB` | `controllers/trigger/decoders/trigger_mazda.cpp` (201) | Done | decoder `initializeMazdaMiataVVtCamShape()`; yaml; NB 3-tooth cam inside CE_TRIG_NB, phase measured for VVT; not usable as a cam decoder with other crank wheels; runs on the engine as trig_rusefi = 43 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 45 | 44 `TT_RENIX_44_2_2` "44/2/2" | `controllers/trigger/decoders/trigger_renix.cpp` (95) | Done | decoder `initializeRenix44_2_2()`; yaml; runs on the engine as trig_rusefi = 44 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn; real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 46 | 45 `TT_RENIX_66_2_2_2` "66/2/2/2" | `controllers/trigger/decoders/trigger_renix.cpp` (95) | Done | decoder `initializeRenix66_2_2()`; yaml; enum comment suspects wrong VR polarity; TT_JEEPRENIX_66_2_2_2 is the corrected one; runs on the engine as trig_rusefi = 45 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn |
| 47 | 46 `TT_HONDA_K_CRANK_12_1` "Honda K 1/12" | `controllers/trigger/decoders/trigger_honda.cpp` (108) | Done | decoder `configureHondaK_12_1()`; yaml; runs on the engine as trig_rusefi = 46 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 48 | 47 `TT_VVT_BOSCH_QUICK_START` "Bosch Quick Start" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `configureQuickStartSenderWheel()`; yaml; runs on the engine as trig_rusefi = 47 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 49 | 48 `TT_TOOTHED_WHEEL_36_2` "36/2" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `initializeSkippedToothTrigger()`; yaml; CE_TRIG_WHEEL 36-2, also table shape "Toyota 36-2"; rusEFI adds a 2nd-gap check (0.7-1.3) for cranking noise; runs on the engine as trig_rusefi = 48 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 50 | 49 `TT_SUBARU_SVX` "Subaru SVX" | `controllers/trigger/decoders/trigger_subaru.cpp` (406) | Done | decoder `initializeSubaru_SVX()`; yaml; runs on the engine as trig_rusefi = 49 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 51 | 50 `TT_SUZUKI_K6A` "Suzuki K6A" | `controllers/trigger/decoders/trigger_suzuki.cpp` (94) | Done | decoder `initializeSuzukiK6A()`; yaml; runs on the engine as trig_rusefi = 50 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 52 | 51 `TT_VVT_SUBARU_7_WITHOUT_6` "Subaru 7 Without 6" | `controllers/trigger/decoders/trigger_subaru.cpp` (406) | Done | decoder `initializeSubaruOnly7()`; yaml; the 7-tooth cam exists only combined with the 6-tooth crank (Subaru 6/7 shape), not as a separate VVT decoder; runs on the engine as trig_rusefi = 51 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 53 | 52 `TT_NISSAN_MR18_CAM_VVT` | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanMRvvt()`; yaml; runs on the engine as trig_rusefi = 52 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 54 | 53 `TT_TRI_TACH` "TriTach" | `controllers/trigger/decoders/trigger_gm.cpp` (180) | Done | decoder `initGmLS24_5deg()`; yaml; rusEFI has configureTriTach commented out ("too dead") and falls through to GM 24x 5 deg; runs on the engine as trig_rusefi = 53 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 55 | 54 `TT_GM_60_2_2_2` "60/2/2/2" | `controllers/trigger/decoders/trigger_gm.cpp` (180) | Done | decoder `configureGm60_2_2_2()`; yaml; runs on the engine as trig_rusefi = 54 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 56 | 55 `TT_SKODA_FAVORIT` "Skoda Favorit" | `controllers/trigger/decoders/trigger_vw.cpp` (47) | Done | decoder `setSkodaFavorit()`; yaml; runs on the engine as trig_rusefi = 55 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 57 | 56 `TT_VVT_BARRA_3_PLUS_1` | `controllers/trigger/decoders/trigger_misc.cpp` (175) | Done | decoder `configureBarra3plus1cam()`; yaml; runs on the engine as trig_rusefi = 56 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 58 | 57 `TT_KAWA_KX450F` "Kawa KX450F" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `configureKawaKX450F()`; yaml; runs on the engine as trig_rusefi = 57 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 59 | 58 `TT_NISSAN_VQ35` "Nissan VQ35" | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanVQ35crank()`; yaml; runs on the engine as trig_rusefi = 58 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn; real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 60 | 59 `TT_VVT_NISSAN_VQ35` | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanVQvvt()`; yaml; runs on the engine as trig_rusefi = 59 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 61 | 60 `TT_NISSAN_VQ30` "Nissan VQ30" | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanVQ30cam()`; yaml; runs on the engine as trig_rusefi = 60 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 62 | 61 `TT_NISSAN_QR25` "Nissan QR25" | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanQR25crank()`; yaml; runs on the engine as trig_rusefi = 61 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn |
| 63 | 62 `TT_VVT_MITSUBISHI_3A92` | `controllers/trigger/decoders/trigger_mitsubishi.cpp` (213) | Done | decoder `initializeVvt3A92()`; yaml; runs on the engine as trig_rusefi = 62 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 64 | 63 `TT_SUBARU_SVX_CRANK_1` "Subaru SVX Crank 1" | `controllers/trigger/decoders/trigger_subaru.cpp` (406) | Done | decoder `initializeSubaru_SVX()`; yaml; same init as TT_SUBARU_SVX (initializeSubaru_SVX); runs on the engine as trig_rusefi = 63 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 65 | 64 `TT_SUBARU_SVX_CAM_VVT` "Subaru SVX Cam VVT" | `controllers/trigger/decoders/trigger_subaru.cpp` (406) | Done | decoder `initializeSubaru_SVX()`; yaml; same init as TT_SUBARU_SVX; runs on the engine as trig_rusefi = 64 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); uses both inputs, so no cam input |
| 66 | 65 `TT_FORD_TFI_PIP_8` "Ford PIP8" | `controllers/trigger/decoders/trigger_ford.cpp` (74) | Done | decoder `configureFordPip8()`; yaml; runs on the engine as trig_rusefi = 65 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 67 | 66 `TT_SUZUKI_G13B` "Suzuki G13B" | `controllers/trigger/decoders/trigger_suzuki.cpp` (94) | Done | decoder `initializeSuzukiG13B()`; yaml; runs on the engine as trig_rusefi = 66 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 68 | 67 `TT_HONDA_K_CAM_4_1` "Honda K 4+1" | `controllers/trigger/decoders/trigger_honda.cpp` (108) | Done | decoder `configureHondaK_4_1()`; yaml; runs on the engine as trig_rusefi = 67 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 69 | 68 `TT_NISSAN_MR18_CRANK` "Nissan MR18 Crank" | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanMR18crank()`; yaml; runs on the engine as trig_rusefi = 68 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn |
| 70 | 69 `TT_TOOTHED_WHEEL_32_2` "32/2" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `initializeSkippedToothTrigger()`; yaml; CE_TRIG_WHEEL 32-2; rusEFI adds a 3rd-gap check against cranking noise; runs on the engine as trig_rusefi = 69 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 71 | 70 `TT_36_2_1` "36/2/1" | `controllers/trigger/decoders/trigger_mitsubishi.cpp` (213) | Done | decoder `initialize36_2_1()`; yaml; runs on the engine as trig_rusefi = 70 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 72 | 71 `TT_36_2_1_1` "36/2/1/1" | `controllers/trigger/decoders/trigger_mitsubishi.cpp` (213) | Done | decoder `initialize36_2_1_1()`; yaml; runs on the engine as trig_rusefi = 71 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 73 | 72 `TT_3_TOOTH_CRANK` "3/0" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `configure3ToothCrank()`; yaml; runs on the engine as trig_rusefi = 72 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn |
| 74 | 73 `TT_VVT_TOYOTA_4_1` | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `initializeSkippedToothTrigger()`; yaml; a 4-1 wheel decodes as the primary wheel on the cam (CE_TRIG_WHEEL, trig_on_cam); not as a VVT cam beside another crank wheel; runs on the engine as trig_rusefi = 73 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 75 | 74 `TT_GM_24x_3` "GM 24x 3 degree" | `controllers/trigger/decoders/trigger_gm.cpp` (180) | Done | decoder `initGmLS24_3deg()`; yaml; runs on the engine as trig_rusefi = 74 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 76 | 75 `TT_60_2_2_F3R` "60/2/2 F3R" | `controllers/trigger/decoders/trigger_renault.cpp` (41) | Done | decoder `initialize60_2_2_Renault_F()`; yaml; runs on the engine as trig_rusefi = 75 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 77 | 76 `TT_MITSU_4G63_CRANK` "Mitsu 4G63 Crank" | `controllers/trigger/decoders/trigger_mitsubishi.cpp` (213) | Done | decoder `initializeMitsubishi4gSymmetricalCrank()`; yaml; runs on the engine as trig_rusefi = 76 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn; real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 78 | 77 `TT_60DEG_TOOTH` "x2 30 Deg camshaft BTDC" | `controllers/trigger/decoders/trigger_misc.cpp` (175) | Done | decoder `configure60degSingleTooth()`; yaml; runs on the engine as trig_rusefi = 77 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 79 | 78 `TT_VVT_MITSUBISHI_4G69` | `controllers/trigger/decoders/trigger_mitsubishi.cpp` (213) | Done | decoder `initializeMitsubishi4G69Cam()`; yaml; runs on the engine as trig_rusefi = 78 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 80 | 79 `TT_VVT_MITSU_6G72` | `controllers/trigger/decoders/trigger_mitsubishi.cpp` (213) | Done | decoder `initializeVvt6G72()`; yaml; runs on the engine as trig_rusefi = 79 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 81 | 80 `TT_6_TOOTH_CRANK` "6/0" | `controllers/trigger/decoders/trigger_universal.cpp` (191) | Done | decoder `configure6ToothCrank()`; yaml; runs on the engine as trig_rusefi = 80 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn |
| 82 | 81 `TT_DAIHATSU_4_CYL` "Daihatsu 4 cylnder" | `controllers/trigger/decoders/trigger_misc.cpp` (175) | Done | decoder `configureDaihatsu4cyl()`; yaml; runs on the engine as trig_rusefi = 81 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 83 | 82 `TT_VVT_MAZDA_L` | `controllers/trigger/decoders/trigger_mazda.cpp` (201) | Done | decoder `initializeMazdaLCam()`; yaml; runs on the engine as trig_rusefi = 82 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 84 | 83 `TT_DEV` "dev" | `controllers/trigger/decoders/trigger_ford.cpp` (74) | N/A | decoder `configureFordCoyote()`; yaml; development alias: same init as TT_VVT_FORD_COYOTE; runs on the engine as trig_rusefi = 83 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 85 | 84 `TT_NISSAN_HR` "Nissan HR" | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanHRcrank()`; yaml; runs on the engine as trig_rusefi = 84 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 86 | 85 `TT_ARCTIC_CAT` "Arctic Cat" | `controllers/trigger/decoders/trigger_misc.cpp` (175) | Partial | decoder `configureArcticCat()`; yaml; shape and decoder ported (identical to rusEFI) and the engine runs it with `twoStroke` set (step 6, twostroke: rusEFI takes the mode from the shape, cefi checks that the tune says it too) |
| 87 | 86 `TT_NISSAN_HR_CAM_IN` "HR12 in" | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanHRvvtIn()`; yaml; runs on the engine as trig_rusefi = 86 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 88 | 87 `TT_HONDA_J30A2_24_1_1` "Honda J30A2" | `controllers/trigger/decoders/trigger_honda.cpp` (108) | Done | decoder `configureHondaJ30A2_24_1_1()`; yaml; runs on the engine as trig_rusefi = 87 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 89 | 88 `TT_CUSTOM_1` "trg88" | `controllers/trigger/decoders/trigger_structure.cpp` (925) | N/A | no decoder of its own; yaml; PUBLIC_API_WEAK customTrigger() hook for custom firmware; default is a single tooth; runs on the engine as trig_rusefi = 88 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 90 | 89 `TT_CUSTOM_2` "trg89" | `controllers/trigger/decoders/trigger_structure.cpp` (925) | N/A | no decoder of its own; yaml; as TT_CUSTOM_1; runs on the engine as trig_rusefi = 89 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 91 | 90 `TT_CHRYSLER_PHASER_v8` "Dodge/Chrysler/Jeep V8 5.7L" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `configureChryslerPhaserV8()`; yaml; runs on the engine as trig_rusefi = 90 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 92 | 91 `TT_TOYOTA_3_TOOTH_UZ` "Toyota UZ 3 Tooth" | `controllers/trigger/decoders/trigger_toyota.cpp` (93) | Done | decoder `initializeUzCam()`; yaml; runs on the engine as trig_rusefi = 91 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 93 | 92 `TT_JEEP_EVD_36_2_2` "Jeep EVD 36/2/2" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `configureJeepEVD_36_2_2()`; yaml; runs on the engine as trig_rusefi = 92 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 94 | 93 `TT_JEEPRENIX_66_2_2_2` "Jeep 66/2/2/2" | `controllers/trigger/decoders/trigger_renix.cpp` (95) | Done | decoder `initializeJeepRenix66_2_2()`; yaml; runs on the engine as trig_rusefi = 93 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn |
| 95 | 94 `TT_SUBARU_7_6_CRANK` "Subaru 6 tooth Crank" | `controllers/trigger/decoders/trigger_subaru.cpp` (406) | Done | decoder `initializeSubaru7_6_crankOnly()`; yaml; cefi has the 6-tooth crank only inside the 6/7 shape, which needs the cam; crank-only (repeats every 180 deg) is not decodable; runs on the engine as trig_rusefi = 94 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn; real-engine captures replayed, identical to rusEFI (tests/captures_test.sh) |
| 96 | 95 `TT_SUZUKI_G16B` "Suzuki G16B" | `controllers/trigger/decoders/trigger_suzuki.cpp` (94) | Done | decoder `initializeSuzukiG16B()`; yaml; enum comment: "we assume this is NOT ready/NOT working"; runs on the engine as trig_rusefi = 95 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 97 | 96 `TT_VIPER_V10_CRANK` | `controllers/trigger/decoders/trigger_subaru.cpp` (406) | Done | decoder `initializeSubaru7_6_crankOnly()`; not in yaml; rusEFI reuses initializeSubaru7_6_crankOnly (case fall-through); runs on the engine as trig_rusefi = 96 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn |
| 98 | 97 `TT_VVT_MITSUBISHI_6G75` | `controllers/trigger/decoders/trigger_mitsubishi.cpp` (213) | Done | decoder `initializeMitsubishi6G75Cam()`; not in yaml; runs on the engine as trig_rusefi = 97 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 99 | 98 `TT_BMW_VANOS_RELUCTOR` | `controllers/trigger/decoders/trigger_bmw.cpp` (27) | Done | decoder `initializeVvtVanosReluctor()`; not in yaml; runs on the engine as trig_rusefi = 98 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 100 | 99 `TT_GM_LT1_OPTISPARK_8` | `controllers/trigger/decoders/trigger_gm.cpp` (180) | Done | decoder `initializeGmLt1Optispark8()`; not in yaml; runs on the engine as trig_rusefi = 99 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 101 | 100 `TT_SUZUKI_36_2_2` | `controllers/trigger/decoders/trigger_suzuki.cpp` (94) | Done | decoder `configureSuzuki36_2_2()`; not in yaml; runs on the engine as trig_rusefi = 100 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 102 | 101 `TT_NISSAN_VK56DE` | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanVK56DEcrank()`; not in yaml; runs on the engine as trig_rusefi = 101 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh); needs a cam input (vvt_cam_in1, vvt_cam_mode1): it repeats within a crank turn |
| 103 | 102 `TT_NISSAN_VK56DE_CAM` | `controllers/trigger/decoders/trigger_nissan.cpp` (293) | Done | decoder `initializeNissanVK56DEcam()`; not in yaml; runs on the engine as trig_rusefi = 102 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 104 | 103 `TT_CHRYSLER_PHASER_v6` "Chrysler Phaser V6 3.6L" | `controllers/trigger/decoders/trigger_chrysler.cpp` (641) | Done | decoder `configureChryslerPhaserV6()`; yaml; runs on the engine as trig_rusefi = 103 with rusEFI's shape and decoder (identical to rusEFI, tests/triggers_test.sh) |
| 105 | 104 `TT_UNUSED` | `controllers/trigger/decoders/trigger_structure.cpp` (925) | N/A | no decoder of its own; not in yaml; sentinel for iterating the enum; falls to default -> shape error |

## Trigger infrastructure (decoding engine, VVT inputs, emulation)

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | TriggerWaveform model: edges on 2 channels, sync-gap ranges, operation modes (crank, cam, 2-stroke, 3/5/6/12-times-crank symmetrical), tdcPosition | `controllers/trigger/decoders/trigger_structure.cpp` (925)<br>`controllers/trigger/decoders/trigger_structure.h` (279)<br>`controllers/trigger/decoders/sync_edge.h` (10)<br>`controllers/trigger/decoders/auto_generated_sync_edge.cpp` (20) | Done | ce_tw.c (TriggerWaveform, TriggerFormDetails angles), ce_tws_init.c (initializeTriggerWaveform), every shape file as ce_tws_<make>.c; identical to rusEFI (tests/triggers_test.sh); run by the engine through ce_trigrf.c. Two-stroke shapes run with `twoStroke` set (step 6) |
| 2 | Generic gap-ratio decoder for any TriggerWaveform (sync, error counting, noise) | `controllers/trigger/trigger_decoder.cpp` (1141)<br>`controllers/trigger/trigger_decoder.h` (350) | Done | ce_tdec.c (decodeTriggerEvent, isSyncPoint incl. the TT_MIATA_VVT rule, findTriggerZeroEventIndex), on the engine through ce_trigrf.c; board override hooks left out (off on rusEFI boards); checked on rusEFI's real-engine captures (tests/captures_test.sh). cefi's own NA/NB/N-M/table decoders remain (NA and NB are the Miata defaults) |
| 3 | Trigger central: edge dispatch, filtering, VVT cam decoding on up to 4 cam inputs (CAM_INPUTS_COUNT), engine phase, sync recovery | `controllers/trigger/trigger_central.cpp` (1456)<br>`controllers/trigger/trigger_central.h` (312) | Partial | ce_tcam.c translates the cam side (handleVvtCamSignal, adjustCrankPhase, syncEnginePhase, crank divider, VVT position per bank/cam, cam gap override) and ce_trigrf.c the shaft side (handleShaftSignal: input selection, rising-only, isToothExpectedNow); 12 rusEFI tests translated with rusEFI's values. Missing: cam inputs 2-4 have no pin (only input 1, which must be the sync cam), MAP-based cam sync (VVT_MAP_V_TWIN) |
| 4 | VVT cam decoders, vvt_mode_e (37 values: single tooth, Toyota 3 tooth, NB, 4G69, Bosch quick start, 4-1, ST170, Barra, VQ, Honda K in/ex, MR18, 3A92, MAP V-twin, Chrysler phaser V6/V8, Skyactiv, VANOS, 4G63, Coyote, 6G72, CBR600, Mazda L, HR12, UZ, Subaru 7, VK56, custom 1-5, ...) mapped to TT shapes by getVvtTriggerType() | `controllers/algo/rusefi_enums.h` (999)<br>`controllers/algo/engine.cpp` (693) | Partial | every vvt_mode_e cam shape decodes (ce_tcam.c, getVvtTriggerType) except VVT_MAP_V_TWIN and CUSTOM_*; offsets, inversion, 2JZ window; msq2cefi imports vvtMode, vvtOffsets, camInputs, engineSyncCam. Live on cam input 1 for rusEFI triggers; cefi's native NB keeps its own cam decoder |
| 5 | Instant RPM (per-tooth angular speed) | `controllers/trigger/instant_rpm_calculator.cpp` (182)<br>`controllers/trigger/instant_rpm_calculator.h` (85) | Done | step 7: ce_irpm (port-instantrpm's, in-place rotation), run by ce_trigrf_edge with the shape's engine cycle (360 on a two-stroke); channels `instantRpm`, `instantRpmRange`; alwaysInstantRpm and the spin-up (ce_spinup) are not merged yet |
| 6 | RPM calculator, cranking/running/spinning-up state | `controllers/engine_cycle/rpm_calculator.cpp` (463)<br>`controllers/engine_cycle/rpm_calculator.h` (199)<br>`controllers/engine_cycle/rpm_calculator_api.h` (24) | Done | ce_trig_rpm + cranking state in ce_engine.c |
| 7 | Self-stimulation / trigger emulator on the ECU (TS_TRIGGER_STIMULATOR_ENABLE, ext_stimulation) | `controllers/trigger/trigger_emulator_algo.cpp` (298)<br>`controllers/trigger/trigger_emulator_algo.h` (35) | Partial | cefi has a separate stimulator firmware (./build.sh stim, ce_stim.c) for NA/NB/N-M on an F407 Discovery; not built into the ECU; the stimulator does not play the library shapes yet (ce_trigrf_edges gives their edges) |
| 8 | Trigger simulator (shape walk used by tests and sync-point search) | `controllers/trigger/trigger_simulator.cpp` (151)<br>`controllers/trigger/trigger_simulator.h` (40) | Done | ce_stim.c shares pattern geometry with the host tests; the sync-point search is ported as ce_tdec_sim_feed / ce_tdec_find_sync |
| 9 | Trigger inputs: EXTI digital capture | `hw_layer/digital_input/trigger/trigger_input_exti.cpp` (87)<br>`hw_layer/digital_input/trigger/trigger_input.cpp` (179)<br>`hw_layer/digital_input/trigger/trigger_input.h` (38)<br>`hw_layer/digital_input/digital_input_exti.cpp` (316) | Done | cefi hw.c EXTI on both edges; ROADMAP M0 wants timer input capture timestamps |
| 10 | Trigger inputs: analog (ADC-sampled VR) decoding | `hw_layer/digital_input/trigger/trigger_input_adc.cpp` (454)<br>`hw_layer/digital_input/trigger/trigger_input_adc.h` (65) | Missing |  |
| 11 | Trigger inputs: comparator-based VR input | `hw_layer/digital_input/trigger/trigger_input_comp.cpp` (156) | Missing |  |
| 12 | VR conditioner threshold PWM vs rpm (vrThreshold) | `controllers/sensors/vr_pwm.cpp` (71)<br>`controllers/sensors/vr_pwm.h` (5) | Missing | used on Hellen/uaEFI/alphax boards; cefi BOARDS.md: Proteus VR inputs unused |
| 13 | Trigger shapes as data: config/triggers.yaml + bin/triggers_to_yaml.py | `config/triggers.yaml` (2085)<br>`../bin/triggers_to_yaml.py` (286) | Missing | not used by cefi; a ready data source for ce_trigtab tables (97 shapes, both edges, sync gaps) |
| 14 | Trigger configuration in the tune (rusefi_config_trigger.txt) | `integration/rusefi_config_trigger.txt` (19) | Partial | cefi: trigger_type, trig_* fields in ce_cfg.h |

## Engine presets (engine_type_e, firmware/config/engines)

One row per `engine_type_e` value (controllers/algo/engine_type_e.h, 106 values) with the function `applyEngineType()` (controllers/algo/engine_type_impl.cpp, 462 lines) calls and the board guard around it. Lines = the preset source file. Presets are mostly data (pins, tables, trigger, sensor types): good port candidates, but most also assign board pins, so they belong with the board they guard on. Also in config/engines: Lua scripts bmw_6hp_mim.lua (244), canam_2021.lua (22), nissan_vq.lua (203), vw_b6.lua (486); canned-tune tables canam_canned.cpp (86), harley_canned.cpp (0, empty), honda_obd1_canned_tables.cpp (28), hyundai_coupe_canned_tables.cpp (74), hyundai_pb_canned.cpp (12), hyundai_pb_canned_tables.cpp (127); mazda_miata_base_maps.cpp (78).

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | 0 `DEFAULT_FRANKENSO` -> `setFrankensoConfiguration` | `config/engines/custom_engine.cpp` (687) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 2 | 1 `MIATA_PROTEUS_TCU` -> `setMiataNB2_Proteus_TCU` | `config/engines/mazda/mazda_miata_vvt.cpp` (494) | Missing | guard: HW_PROTEUS \|\| EFI_SIMULATOR; NB2 on Proteus with transmission control |
| 3 | 2 `DODGE_NEON_1995` -> `setDodgeNeon1995EngineConfiguration` | `config/engines/dodge_neon.cpp` (171) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 4 | 3 `FORD_ASPIRE_1996` -> `setFordAspireEngineConfiguration` | `config/engines/ford_aspire.cpp` (27) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 5 | 4 `MRE_SECONDARY_CAN` -> `mreSecondaryCan` | `config/engines/custom_engine.cpp` (687) | N/A | guard: HW_MICRO_RUSEFI; test/bench/QC/body-control or placeholder value |
| 6 | 5 `GM_SBC_GEN3` -> `setGmLs4` | `config/engines/gm_ls_4.cpp` (258) | Missing | guard: defined(HW_HELLEN_UAEFI) \|\| defined(HW_HELLEN_UAEFI121) \|\| defined(HW_HELLEN_SUPER_UAEFI)  |
| 7 | 6 `HARLEY` -> `setHarley` | `config/engines/harley.cpp` (188) | Missing | guard: HW_PROTEUS \|\| HW_HELLEN |
| 8 | 7 `FORD_INLINE_6_1995` -> `setFordInline6` | `config/engines/ford_1995_inline_6.cpp` (65) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 9 | 8 `GY6_139QMB` -> `setGy6139qmbDefaultEngineConfiguration` | `config/engines/GY6_139QMB.cpp` (41) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 10 | 9 `POLARIS_RZR` -> `setMaverickX3` | `config/engines/canam.cpp` (117) | Missing | guard: HW_PROTEUS \|\| HW_HELLEN |
| 11 | 10 `MAZDA_MIATA_NA96` -> `setMazdaMiata96` | `config/engines/mazda/mazda_miata_na8.cpp` (58) | Partial | guard: HW_HELLEN; cefi CE_PRESET_NA8_96 |
| 12 | 11 `FORD_COYOTE` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 13 | 12 `MITSUBISHI_3A92` -> `setMitsubishi3A92` | `config/engines/mitsubishi_3A92.cpp` (17) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 14 | 13 `TOYOTA_1NZ_FE` -> `setToyota1NZFE` | `config/engines/toyota_1NZ_FE.cpp` (9) | Missing | guard: HW_HELLEN |
| 15 | 14 `FORD_ESCORT_GT` -> `setFordEscortGt` | `config/engines/ford_festiva.cpp` (45) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 16 | 15 `FUEL_BENCH` -> `fuelBenchMode` | `config/engines/custom_engine.cpp` (687) | N/A | no board guard; test/bench/QC/body-control or placeholder value |
| 17 | 16 `BMW_N52` -> `bmwN52` | `config/engines/bmw.cpp` (59) | Missing | no board guard |
| 18 | 17 `TCU_4R70W` -> `configureTcu4R70W` | `controllers/tcu/tc_4.cpp` (414) | Missing | guard: EFI_TCU \|\| EFI_SIMULATOR |
| 19 | 18 `TEST_33816` -> `setTest33816EngineConfiguration` | `config/engines/custom_engine.cpp` (687) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 20 | 19 `TEST_ROTARY` -> `setRotary` | `config/engines/custom_engine.cpp` (687) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 21 | 20 `MAZDA_MIATA_NC` -> `setMazdaMiataNC` | `config/engines/mazda/mazda_miata_nc.cpp` (34) | Missing | guard: defined(HW_HELLEN_SUPER_UAEFI) \|\| defined(HW_HELLEN_8CHAN) \|\| EFI_SIMULATOR \|\| EFI_UNIT_TE; TT_36_2_2_2 + VVT_MAZDA_L, COP |
| 22 | 21 `ET_BOSCH_QUICK_START` -> `setTestEngineBoschQuickStart` | `config/engines/test_engine.cpp` (136) | N/A | guard: EFI_UNIT_TEST \|\| EFI_SIMULATOR; test/bench/QC/body-control or placeholder value |
| 23 | 22 `BMW_M52` -> `bmwM52` | `config/engines/bmw.cpp` (59) | Missing | no board guard |
| 24 | 23 `MRE_BODY_CONTROL` -> `mreBCM` | `config/engines/custom_engine.cpp` (687) | N/A | guard: HW_MICRO_RUSEFI; test/bench/QC/body-control or placeholder value |
| 25 | 24 `ET_TEST_WITH_BOSCH_QUICK_START` -> `setTestEngineWithBoschQuickStartCam` | `config/engines/test_engine.cpp` (136) | N/A | guard: EFI_UNIT_TEST \|\| EFI_SIMULATOR; test/bench/QC/body-control or placeholder value |
| 26 | 25 `PROTEUS_LUA_DEMO` -> `proteusLuaDemo` | `config/engines/custom_engine.cpp` (687) | N/A | guard: HW_PROTEUS \|\| EFI_SIMULATOR; test/bench/QC/body-control or placeholder value |
| 27 | 26 `TEST_ENGINE` -> `setTestCamEngineConfiguration` | `config/engines/test_engine.cpp` (136) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 28 | 27 `GM_SBC_GEN4` -> `setGmLs4` | `config/engines/gm_ls_4.cpp` (258) | Missing | guard: defined(HW_HELLEN_UAEFI) \|\| defined(HW_HELLEN_UAEFI121) \|\| defined(HW_HELLEN_SUPER_UAEFI)  |
| 29 | 28 `TEST_CRANK_ENGINE` -> `setTestCrankEngineConfiguration` | `config/engines/test_engine.cpp` (136) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 30 | 29 `SACHS` -> `setSachs` | `config/engines/sachs.cpp` (30) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 31 | 30 `PROTEUS_ANALOG_PWM_TEST` -> `setProteusAnalogPwmTest` | `config/engines/test_engine.cpp` (136) | N/A | guard: HW_PROTEUS \|\| EFI_SIMULATOR && defined(HARDWARE_CI) \|\| EFI_SIMULATOR; test/bench/QC/body-control or placeholder value |
| 32 | 31 `UNUSED31` -> `setEngineBMW_M73_microRusEfi` | `config/engines/bmw_m73_mre.cpp` (106) | N/A | guard: HW_MICRO_RUSEFI; test/bench/QC/body-control or placeholder value |
| 33 | 32 `VW_ABA` -> `setVwAba` | `config/engines/vw.cpp` (85) | Missing | guard: defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H743) \|\| defined(HW_FRANKENSO) \|\| HW_PROTEUS  |
| 34 | 33 `ME17_9_MISC` -> `setSlingshot` | `config/engines/slingshot.cpp` (40) | Missing | guard: HW_PROTEUS \|\| HW_HELLEN |
| 35 | 34 `MAZDA_MIATA_NA6` -> `setMazdaMiataNA6` | `config/engines/mazda/mazda_miata_1_6.cpp` (295) | Partial | guard: HW_HELLEN; cefi has its own NA6 preset (CE_PRESET_NA6, ce_presets.c) for miata-ecus; rusEFI one targets the Hellen NA6 board (TT_MAZDA_MIATA_NA, wasted spark, batch) |
| 36 | 35 `POLARIS` -> `setSlingshot` | `config/engines/slingshot.cpp` (40) | Missing | guard: HW_PROTEUS \|\| HW_HELLEN |
| 37 | 36 `HELLEN_128_MERCEDES_4_CYL` -> `setHellenMercedes128_4_cyl` | `config/engines/mercedes.cpp` (39) | Missing | guard: defined(HW_HELLEN_MERCEDES) \|\| EFI_SIMULATOR |
| 38 | 37 `MRE_SUBARU_EJ18` -> `setSubaruEJ18_MRE` | `config/engines/subaru.cpp` (130) | Missing | guard: HW_MICRO_RUSEFI |
| 39 | 38 `DISCOVERY_PDM` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 40 | 39 `PROTEUS_VW_B6` -> `setProteusVwPassatB6` | `config/engines/vw_b6.cpp` (256) | Missing | guard: HW_PROTEUS \|\| EFI_SIMULATOR |
| 41 | 40 `FRANKENSO_BMW_M73_F` -> `setBMW_M73_TwoCoilUnitTest` | `config/engines/bmw_m73.cpp` (211) | Missing | guard: defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H743) \|\| defined(HW_FRANKENSO) \|\| HW_PROTEUS  |
| 42 | 41 `FRANKENSO_MIATA_NA6_MAP` -> `setMiataNA6_MAP_Frankenso` | `config/engines/mazda/mazda_miata_1_6.cpp` (295) | Partial | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; same car as CE_PRESET_NA6; Frankenso pin-out |
| 43 | 42 `UNUSED42` -> `proteusLuaDemo` | `config/engines/custom_engine.cpp` (687) | N/A | guard: HW_PROTEUS \|\| EFI_SIMULATOR; test/bench/QC/body-control or placeholder value |
| 44 | 43 `HONDA_600` -> `setHonda600` | `config/engines/honda_600.cpp` (32) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 45 | 44 `TOYOTA_2JZ_GTE_VVTi` -> `setToyota_2jz_vics` | `config/engines/toyota_jz.cpp` (78) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 46 | 45 `TEST_ENGINE_VVT` -> `setTestVVTEngineConfiguration` | `config/engines/test_engine.cpp` (136) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 47 | 46 `ET_DODGE_NEON_2003` -> `setDodgeNeonNGCEngineConfiguration` | `config/engines/dodge_neon.cpp` (171) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 48 | 47 `GM_LCV` -> `setGmLcv` | `config/engines/gm_sbc.cpp` (310) | Missing | no board guard |
| 49 | 48 `TEST_DC_WASTEGATE_DISCOVERY` -> `setTestDcWastegateConfiguration` | `config/engines/test_engine.cpp` (136) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 50 | 49 `GM_SBC_GEN5` -> `setGmSbcGen5` | `config/engines/gm_sbc.cpp` (310) | Missing | no board guard |
| 51 | 50 `BMW_M73_MRE` -> `setEngineBMW_M73_microRusEfi` | `config/engines/bmw_m73_mre.cpp` (106) | Missing | guard: HW_MICRO_RUSEFI |
| 52 | 51 `BMW_M73_MRE_SLAVE` -> `setEngineBMW_M73_microRusEfi` | `config/engines/bmw_m73_mre.cpp` (106) | Missing | guard: HW_MICRO_RUSEFI |
| 53 | 52 `TEST_ISSUE_366_BOTH` -> `setTestEngineIssue366both` | `config/engines/test_engine.cpp` (136) | N/A | guard: EFI_UNIT_TEST \|\| EFI_SIMULATOR; test/bench/QC/body-control or placeholder value |
| 54 | 53 `TEST_ISSUE_366_RISE` -> `setTestEngineIssue366rise` | `config/engines/test_engine.cpp` (136) | N/A | guard: EFI_UNIT_TEST \|\| EFI_SIMULATOR; test/bench/QC/body-control or placeholder value |
| 55 | 54 `MAVERICK_X3` -> `setMaverickX3` | `config/engines/canam.cpp` (117) | Missing | guard: HW_PROTEUS \|\| HW_HELLEN |
| 56 | 55 `GM_LTG` -> `setGmLtg` | `config/engines/gm_sbc.cpp` (310) | Missing | no board guard |
| 57 | 56 `SUBARU_2011` -> `setSubaru2011` | `config/engines/subaru.cpp` (130) | Missing | guard: defined(HW_SUBARU_2011) \|\| defined(HW_HELLEN_8CHAN) \|\| HW_PROTEUS |
| 58 | 57 `HELLEN_HONDA_BCM` -> `setHondaCivicBcm` | `config/engines/honda.cpp` (87) | N/A | guard: HW_HELLEN; test/bench/QC/body-control or placeholder value |
| 59 | 58 `ETB_BENCH_ENGINE` -> `setEtbTestConfiguration` | `config/engines/custom_engine.cpp` (687) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 60 | 59 `FRANKENSO_TEST_33810` -> `setDiscovery33810Test` | `config/engines/custom_engine.cpp` (687) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 61 | 60 `L9779_BENCH_ENGINE` -> `setL9779TestConfiguration` | `config/engines/custom_engine.cpp` (687) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 62 | 61 `EEPROM_BENCH_ENGINE` -> `setEepromTestConfiguration` | `config/engines/custom_engine.cpp` (687) | N/A | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74; test/bench/QC/body-control or placeholder value |
| 63 | 62 `MRE_VW_B6` -> `setMreVwPassatB6` | `config/engines/vw_b6.cpp` (256) | Missing | guard: HW_MICRO_RUSEFI |
| 64 | 63 `PROTEUS_BMW_M73` -> `setEngineBMW_M73_Proteus` | `config/engines/bmw_m73.cpp` (211) | Missing | guard: HW_PROTEUS \|\| EFI_SIMULATOR |
| 65 | 64 `DODGE_RAM` -> `setDodgeRam1996` | `config/engines/dodge_ram.cpp` (34) | Missing | guard: defined(HW_FRANKENSO) \|\| EFI_SIMULATOR \|\| defined(HW_NUCLEO_F767) \|\| defined(HW_NUCLEO_H74 |
| 66 | 65 `GM_LNF` -> `setGmLnf` | `config/engines/gm_sbc.cpp` (310) | Missing | no board guard |
| 67 | 66 `HONDA_OBD1` -> `setHondaObd1` | `config/engines/honda_obd1.cpp` (69) | Missing | no board guard |
| 68 | 67 `FORD_ECOBOOST` -> `setFordEcoboost` | `config/engines/ford_ecoboost.cpp` (17) | Missing | guard: HW_PROTEUS \|\| HW_HELLEN_4CHAN \|\| HW_HELLEN_8CHAN \|\| HW_HELLEN_4K_GDI |
| 69 | 68 `MERCEDES_M111` -> `setMercedesM111EngineConfiguration` | `config/engines/m111.cpp` (92) | Missing | guard: HW_MICRO_RUSEFI \|\| HW_PROTEUS |
| 70 | 69 `MAZDA_MIATA_NB2` -> `setMazdaMiataNB2` | `config/engines/mazda/mazda_miata_vvt.cpp` (494) | Partial | guard: HW_HELLEN; cefi CE_PRESET_NB2_EARLY / CE_PRESET_NB2 (TT_MIATA_VVT + VVT_MIATA_NB) |
| 71 | 70 `SUBARU_EG33` -> `setSubaruEG33Defaults` | `config/engines/subaru.cpp` (130) | Missing | guard: defined(HW_SUBARU_EG33) \|\| EFI_SIMULATOR |
| 72 | 71 `HELLEN_121_VAG_4_CYL` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 73 | 72 `HELLEN_121_NISSAN_6_CYL` -> `setHellen121nissanVQ` | `config/engines/nissan_vq.cpp` (87) | Missing | guard: HW_HELLEN_NISSAN |
| 74 | 73 `PROTEUS_STIM_QC` -> `proteusStimQc` | `config/engines/custom_engine.cpp` (687) | N/A | guard: HW_PROTEUS \|\| EFI_SIMULATOR; test/bench/QC/body-control or placeholder value |
| 75 | 74 `HELLEN_4CHAN_STIM_QC` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 76 | 75 `HELLEN_2CHAN_STIM_QC` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 77 | 76 `HELLEN_154_VAG` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 78 | 77 `VAG_5_CYL` -> `setVag_5_cyl` | `config/engines/vw.cpp` (85) | Missing | guard: defined(HW_HELLEN_121_VAG) \|\| defined(HW_HELLEN_UAEFI) \|\| defined(HW_HELLEN_UAEFI121) \|\| E |
| 79 | 78 `HELLEN_121_VAG_V6_CYL` -> `setHellen121Vag_v6_cyl` | `config/engines/vw.cpp` (85) | Missing | guard: defined(HW_HELLEN_121_VAG) \|\| EFI_SIMULATOR |
| 80 | 79 `HELLEN_121_VAG_VR6_CYL` -> `setHellen121Vag_vr6_cyl` | `config/engines/vw.cpp` (85) | Missing | guard: defined(HW_HELLEN_121_VAG) \|\| EFI_SIMULATOR |
| 81 | 80 `MAZDA_MIATA_NA94` -> `setMazdaMiataNA94` | `config/engines/mazda/mazda_miata_1_6.cpp` (295) | Partial | guard: HW_HELLEN; cefi CE_PRESET_NA8_94 |
| 82 | 81 `HELLEN_121_VAG_8_CYL` -> `setHellen121Vag_8_cyl` | `config/engines/vw.cpp` (85) | Missing | guard: defined(HW_HELLEN_121_VAG) \|\| EFI_SIMULATOR |
| 83 | 82 `HELLEN_154_HYUNDAI_COUPE_BK1` -> `setGenesisCoupeBK1` | `config/engines/hyundai.cpp` (450) | Missing | guard: HW_HELLEN_HYUNDAI |
| 84 | 83 `MAZDA_MIATA_NB1` -> `setMazdaMiataNB1` | `config/engines/mazda/mazda_miata_vvt.cpp` (494) | Partial | guard: HW_HELLEN; cefi CE_PRESET_NB1 |
| 85 | 84 `HELLEN_121_NISSAN_4_CYL` -> `setHellen121nissanQR` | `config/engines/nissan_vq.cpp` (87) | Missing | guard: HW_HELLEN_NISSAN |
| 86 | 85 `HELLEN_121_NISSAN_8_CYL` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 87 | 86 `MAZDA_MIATA_NB2_36` -> `setMazdaMiataNB2_36` | `config/engines/mazda/mazda_miata_vvt.cpp` (494) | Partial | guard: HW_HELLEN; NB2 on a 36-1 wheel (TT_TOOTHED_WHEEL_36_1); cefi decodes the wheel, no preset |
| 88 | 87 `HELLEN_121_NISSAN_ALMERA_N16` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 89 | 88 `HELLEN_128_MERCEDES_6_CYL` -> `setHellenMercedes128_6_cyl` | `config/engines/mercedes.cpp` (39) | Missing | guard: defined(HW_HELLEN_MERCEDES) \|\| EFI_SIMULATOR |
| 90 | 89 `HELLEN_128_MERCEDES_8_CYL` -> `setHellenMercedes128_8_cyl` | `config/engines/mercedes.cpp` (39) | Missing | guard: defined(HW_HELLEN_MERCEDES) \|\| EFI_SIMULATOR |
| 91 | 90 `HONDA_K` -> `setHondaK` | `config/engines/honda_k_dbc.cpp` (115) | Missing | guard: HW_PROTEUS \|\| HW_HELLEN_HONDA |
| 92 | 91 `HONDA_OBD2A` -> `setProteusHondaOBD2A` | `config/engines/honda_k_dbc.cpp` (115) | Missing | guard: HW_PROTEUS \|\| EFI_SIMULATOR |
| 93 | 92 `SIMULATOR_CONFIG` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 94 | 93 `TEST_ISSUE_6451` -> `testEngine6451` | `config/engines/custom_engine.cpp` (687) | N/A | no board guard; test/bench/QC/body-control or placeholder value |
| 95 | 94 `UNUSED94` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 96 | 95 `HELLEN_154_HYUNDAI_COUPE_BK2` -> `setGenesisCoupeBK2` | `config/engines/hyundai.cpp` (450) | Missing | guard: HW_HELLEN_HYUNDAI |
| 97 | 96 `WASTEGATE_PROTEUS_TEST` -> `proteusDcWastegateTest` | `config/engines/custom_engine.cpp` (687) | N/A | guard: HW_PROTEUS \|\| EFI_SIMULATOR; test/bench/QC/body-control or placeholder value |
| 98 | 97 `UNUSED_97` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 99 | 98 `GM_SBC` -> `setGmSbc` | `config/engines/gm_sbc.cpp` (310) | Missing | guard: defined(HW_HELLEN_UAEFI) \|\| defined(HW_HELLEN_UAEFI121) \|\| defined(HW_HELLEN_SUPER_UAEFI)  |
| 100 | 99 `MINIMAL_PINS` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 101 | 100 `TEST_100` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 102 | 101 `TEST_101` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 103 | 102 `UNUSED102` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 104 | 103 `PROTEUS_NISSAN_VQ35` -> `setProteusNissanVQ` | `config/engines/nissan_vq.cpp` (87) | Missing | guard: HW_PROTEUS \|\| EFI_SIMULATOR |
| 105 | 104 `HYUNDAI_PB` -> `setHyundaiPb` | `config/engines/hyundai.cpp` (450) | Missing | guard: HW_PROTEUS \|\| HW_HELLEN_4CHAN \|\| HW_HELLEN_8CHAN \|\| HW_HELLEN_4K_GDI |
| 106 | 105 `UNUSED_105` -> `(none: board defaults only)` | `controllers/algo/engine_type_impl.cpp` (462) | N/A | no board guard; no case in applyEngineType(): nothing to port beyond the board defaults |
| 107 | Lua scripts shipped with presets | `config/engines/bmw_6hp_mim.lua` (244)<br>`config/engines/canam_2021.lua` (22)<br>`config/engines/nissan_vq.lua` (203)<br>`config/engines/vw_b6.lua` (486) | Missing | cluster/TCU/CAN glue; cefi plans data-defined CAN instead (ROADMAP M6) |
| 108 | Canned tune tables | `config/engines/canam_canned.cpp` (86)<br>`config/engines/harley_canned.cpp` (0)<br>`config/engines/honda_obd1_canned_tables.cpp` (28)<br>`config/engines/hyundai_coupe_canned_tables.cpp` (74)<br>`config/engines/hyundai_pb_canned.cpp` (12)<br>`config/engines/hyundai_pb_canned_tables.cpp` (127)<br>`config/engines/mazda/mazda_miata_base_maps.cpp` (78) | Missing | pure data |
| 109 | Shared defaults applied before any preset (base engine, fuel, ignition, cranking) | `controllers/algo/defaults` (1462) | Partial | cefi ce_cfg_defaults.c (NA6 factory tune) |

## Fuel

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Speed density airmass (ideal gas, VE x MAP) | `controllers/algo/airmass/speed_density_airmass.cpp` (192)<br>`controllers/algo/airmass/speed_density_airmass.h` (35)<br>`controllers/algo/airmass/speed_density_base.cpp` (29)<br>`controllers/algo/airmass/airmass.cpp` (122) | Done | ce_engine.c sd_air_ug |
| 2 | Charge temperature model (tChargeMode: RPM+TPS, air-mass interpolation, table) | `controllers/math/speed_density.cpp` (111)<br>`controllers/math/speed_density.h` (17) | Done | ported: ce_fuel.c ce_fx_tcharge* (getTChargeCoefficient, getTCharge, updateTChargeK: RPM+TPS, air interpolation, table, rate limit); tchg_mode 0 keeps the IAT; msq2cefi turns it on for rusEFI tunes; rounded to 0.1 C |
| 3 | Alpha-N airmass | `controllers/algo/airmass/alphan_airmass.cpp` (36)<br>`controllers/algo/airmass/alphan_airmass.h` (10) | Done | load_mode = alpha-N, air at baro |
| 4 | MAF airmass (MAF 1 and MAF 2, filter) | `controllers/algo/airmass/maf_airmass.cpp` (70)<br>`controllers/algo/airmass/maf_airmass.h` (16)<br>`controllers/sensors/impl/maf.cpp` (72)<br>`init/sensor/init_maf.cpp` (99) | Partial | cefi: one MAF, 16-point curve on AUX3; no second bank, no filter parameter |
| 5 | Lua airmass model (LM_LUA) | `controllers/algo/airmass/lua_airmass.h` (17) | Missing | depends on Lua |
| 6 | Predictive MAP (AE_MODE_PREDICTIVE_MAP) and MAP fallback | `controllers/algo/airmass/speed_density_airmass.cpp` (192) | Partial | cefi has the MAP-failure estimate from TPS x rpm (mest table); no predictive MAP |
| 7 | Fuel computer: cycle fuel, target lambda table, stoich incl. flex blend, load-axis override | `controllers/algo/fuel/fuel_computer.cpp` (113)<br>`controllers/algo/fuel/fuel_computer.h` (39)<br>`controllers/algo/fuel/fuel_computer.txt` (34) | Partial | cefi lambda 8x8 vs rpm/MAP; no TPS/pedal/cyl-filling axis override |
| 8 | VE table blends (veBlends) and target AFR blends (targetAfrBlends) | `integration/rusefi_config.txt` (2988) | Missing | blend_table_s in rusefi_config.txt; applied in fuel_math/airmass |
| 9 | Second VE / ignition tables, switch by pin or blend (page 4) | `controllers/second_tables.cpp` (88)<br>`controllers/second_tables.h` (25)<br>`integration/config_page_4.txt` (36) | Missing | FEATURES.md: "Multiple tunes / table switching / blending: Not done" |
| 10 | Separate idle VE table (useSeparateVeForIdle) | `integration/rusefi_config.txt` (2988) | Partial | ported: ce_fx_idle_ve (getVe idle blend), 4x4 table, ve_idle_on; idleVeOverrideMode not carried |
| 11 | Fuel math top level: running fuel, corrections chain, injection mass, duty cycle | `controllers/algo/fuel_math.cpp` (563)<br>`controllers/algo/fuel_math.h` (46) | Done | ce_engine.c fuel path |
| 12 | Coolant fuel correction (warm-up) | `controllers/algo/fuel_math.cpp` (563) | Done | wue 8-point curve |
| 13 | IAT fuel correction curve (getIatFuelCorrection) | `controllers/algo/fuel_math.cpp` (563) | Done | ported: ce_fx_iat_corr (getIatFuelCorrection), 8 points (rusEFI 16); a failed IAT gives 1.0 |
| 14 | Post-cranking (after-start) enrichment | `controllers/algo/fuel_math.cpp` (563) | Done | ase vs coolant, fades over ase_time |
| 15 | Cranking fuel (base vs CLT, cycle-count, TPS multipliers), flood clear | `controllers/algo/fuel_math.cpp` (563)<br>`controllers/algo/defaults/default_cranking.cpp` (93) | Partial | cefi crank_pw vs CLT + flood clear; TPS multiplier ported (crank_tps, getCrankingFuel3); no cycle-count multiplier |
| 16 | Prime pulse at key-on (skips by key-cycle counter) | `controllers/engine_cycle/prime_injection.cpp` (157)<br>`controllers/engine_cycle/prime_injection.h` (40)<br>`controllers/engine_cycle/prime_injection.txt` (5) | Done | rusEFI's behaviour (step 6, enginetests): the pulse is due `primingDelay` (tune, 0.5 s) + 100 ms after key-on, not without a coolant reading, not in flood clear, not under a fuel cut or with the engine turning; one shot per power-up (rusEFI counts key cycles in backup RAM); the duration is cefi's pulse-width curve, rusEFI's is a fuel mass through the injector model; prime vs coolant |
| 17 | Barometric correction table (baro x rpm) and baro source | `controllers/algo/fuel_math.cpp` (563)<br>`init/sensor/init_baro.cpp` (27) | Done | ported: ce_fx_baro_corr (getBaroCorrection, 4x4 baro x rpm); the barometer is cefi's MAP-at-stop reading (no baro sensor on the boards); msq2cefi enables it only if the rusEFI tune had a baro sensor |
| 18 | TPS acceleration enrichment (ms adder, % adder, predictive MAP, Lua modes) | `controllers/algo/accel_enrichment.cpp` (316)<br>`controllers/algo/accel_enrichment.h` (64)<br>`controllers/algo/tps_accel_state.txt` (37)<br>`controllers/algo/accel_enrichment.engineConfiguration.txt` (6) | Partial | cefi: % adder from TPS-rate curve with decay only |
| 19 | Wall wetting (tau/beta) model | `controllers/algo/wall_fuel.cpp` (188)<br>`controllers/algo/wall_fuel.h` (60)<br>`controllers/algo/wall_fuel_state.txt` (13) | Partial | ported: ce_fx_wall_* (WallFuel::adjust, computeTau/Beta, complex model); the film is advanced once per engine cycle in the slow loop, not per injection; no flex-fuel multipliers |
| 20 | Flex transient / ethanol fuel handling | `controllers/algo/flex_transient.h` (37) | Partial | cefi flex stoich blend, timing, cranking; no transient model |
| 21 | Injector model: dead time vs battery, flow | `controllers/algo/fuel/injector_model.cpp` (334)<br>`controllers/algo/fuel/injector_model.h` (95)<br>`controllers/algo/fuel/batt_lag_corr_curve.h` (8) | Done | dead 8-point curve |
| 22 | Injector small-pulse non-linearity (polynomial adder, Ford model) | `controllers/algo/fuel/injector_model.cpp` (334) | Done | InjectorNonlinearMode; ported: ce_fx_inj_poly / ce_fx_inj_ford (correctInjectionPolynomial, Ford dual slope); applied before cefi's per-cylinder trim (rusEFI: after) |
| 23 | Injector fuel-pressure compensation (fixed, sensed rail, HPFP manual) | `controllers/algo/fuel/injector_model.cpp` (334) | Partial | cefi fps_comp = fixed rail pressure only |
| 24 | Secondary (stage 2) injectors: model, fraction table, pins | `controllers/algo/fuel_math.cpp` (563)<br>`controllers/engine_cycle/fuel_schedule.cpp` (252) | N/A | miata-ecus has four injector drivers; Proteus could use it |
| 25 | Injection modes: simultaneous, sequential, batch, single point | `controllers/algo/fuel_math.cpp` (563) | Partial | cefi: batch, sequential, simultaneous; no single point |
| 26 | Injection phase table and timing mode (end / start / centre) | `controllers/engine_cycle/fuel_schedule.cpp` (252)<br>`controllers/engine_cycle/fuel_schedule.h` (123) | Partial | cefi inj_phase 8x8 = end angle only |
| 27 | Per-cylinder fuel trim tables (rpm x load per cylinder) | `controllers/algo/fuel_math.cpp` (563) | Partial | cefi one % per cylinder |
| 28 | Short-term fuel trim (regions idle/overrun/power/cruise, per bank, cylinderBankSelect) | `controllers/math/closed_loop_fuel.cpp` (212)<br>`controllers/math/closed_loop_fuel.h` (57)<br>`controllers/math/closed_loop_fuel_cell.cpp` (87)<br>`controllers/math/closed_loop_fuel_cell.h` (45)<br>`controllers/math/short_term_fuel_trim_state.txt` (12) | Partial | cefi stft idle/cruise/power, one bank |
| 29 | Long-term fuel trim (learn, store to flash, apply to VE) | `controllers/long_term_fuel_trim.cpp` (375)<br>`controllers/long_term_fuel_trim.h` (70)<br>`controllers/long_term_fuel_trim_state.txt` (17) | Missing |  |
| 30 | Deceleration fuel cut (overrun/decel modes, VSS and gear conditions, timing retard ramp) | `controllers/algo/fuel/dfco.cpp` (149)<br>`controllers/algo/fuel/dfco.h` (34) | Partial | cefi delay, rpm hysteresis, TPS/MAP/CLT; no VSS/gear/decel mode/retard |
| 31 | WOT enrichment (AFR adder over time at WOT) | `controllers/modules/wot_enrichment` (81) | Done | ported: ce_fx_wot_lambda (wot_enrichment.cpp, AFR adder over time); no separate state-machine enable |
| 32 | Antilag fuel correction (getFuelALSCorrection) | `controllers/algo/fuel_math.cpp` (563) | Missing | see Limits: antilag |
| 33 | Fuel pressure regulator compensation for returnless rail | `controllers/algo/fuel/injector_model.cpp` (334) | Done | fixed regulator pressure (fps_ref/fps_rail) |
| 34 | Fuel consumption / trip odometer | `controllers/modules/trip_odometer` (141)<br>`controllers/algo/odometer.h` (21) | Partial | ported: trip computer (trip_odometer.cpp) with fuel rate/used, distance, run and ignition time as output channels; counted per engine cycle, rate from mass x rpm |
| 35 | Injector dead-time autotune module | `controllers/modules/injector_deadtime_autotune` (28) | Missing | stub module (5-line .cpp) |

## Ignition

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Main advance table, ignition load axis, minimumIgnitionTiming clamp | `controllers/algo/ignition/ignition_state.cpp` (443)<br>`controllers/algo/ignition/ignition_state.h` (21)<br>`controllers/algo/advance_map.h` (21)<br>`controllers/algo/ignition/ignition_state.txt` (34) | Done | ign 16x16 |
| 2 | Ignition blends (ignBlends) and second ignition table (pin or blend) | `controllers/algo/ignition/ignition_state.cpp` (443)<br>`controllers/second_tables.cpp` (88) | Library (not wired) | step 7: ce_igx / ce_blend: the second table (page 4) and the four ignBlends (blend area) are read in place |
| 3 | IAT timing correction (2-D, load x IAT) | `controllers/algo/ignition/ignition_state.cpp` (443) | Library (not wired) | cefi 8-point curve vs IAT; step 7: ce_igx: ignitionIatCorrTable on the tune (rusEFI's default, non-zero) |
| 4 | CLT timing correction (2-D, load x CLT) | `controllers/algo/ignition/ignition_state.cpp` (443) | Library (not wired) | cefi 8-point curve vs CLT; step 7: ce_igx: ignitionCltCorrTable on the tune |
| 5 | Separate idle advance table with TPS blend to running | `controllers/algo/ignition/ignition_state.cpp` (443) | Library (not wired) | cefi has idle timing control (proportional), not an idle table; step 7: ce_igx: useSeparateAdvanceForIdle, idleAdvance (ign area) |
| 6 | Idle timing control (getIdleTimingAdjustment, PID) | `controllers/actuators/idle_thread.cpp` (592) | Library (not wired) | cefi proportional + clamp; step 7: ce_ix timing PID (idleTimingPid, soft entry) |
| 7 | Cranking advance (fixed or table) and cranking->running taper | `controllers/algo/ignition/ignition_state.cpp` (443) | Library (not wired) | cefi fixed crank_advance; step 7: ce_igx: crankingAdvance table, or the cranking angle to the running one (page 1 crank_advance, crank_rpm) |
| 8 | Fixed timing mode (timing light) | `controllers/algo/ignition/ignition_state.cpp` (443) | Done | timing_mode |
| 9 | Per-cylinder timing trim tables | `controllers/algo/ignition/ignition_state.cpp` (443) | Library (not wired) | cefi one value per cylinder; step 7: ce_igx: ignTrims1..12 on the tune |
| 10 | Dwell vs rpm table + battery-voltage multiplier curve, cranking dwell | `controllers/algo/ignition/ignition_state.cpp` (443) | Library (not wired) | cefi dwell vs battery (8 pts), crank_dwell, max_dwell; no rpm axis; step 7: ce_igx: sparkDwell*, dwellVoltageCorr*, duty mode (cranking dwell is page 1 crank_dwell) |
| 11 | Multispark | `controllers/algo/ignition/ignition_state.cpp` (443)<br>`controllers/engine_cycle/spark_logic.cpp` (741) | Library (not wired) | getMultiSparkCount, overFireSparkAndPrepareNextSchedule; step 7: ce_igx: multispark on the tune (multisparkMaxExtraSparkCount is 1..5) |
| 12 | Spark scheduling: dwell start, fire, overdwell guard, coil duty | `controllers/engine_cycle/spark_logic.cpp` (741)<br>`controllers/engine_cycle/spark_logic.h` (17) | Done | ce_engine.c coil scheduling |
| 13 | Ignition modes: one coil, individual (COP), wasted spark, two coils | `controllers/engine_cycle/spark_logic.cpp` (741) | Partial | cefi single/COP/wasted; no IM_TWO_COILS |
| 14 | Trailing spark (rotary, trailingCoilPins) | `controllers/engine_cycle/spark_logic.cpp` (741) | Library (not wired) | step 7: ce_igx: trailingSpark* on the tune |
| 15 | Spark hardware latency correction | `controllers/algo/ignition/ignition_state.cpp` (443) | Library (not wired) | step 7: ce_igx: sparkHardwareLatencyCorrection on the tune |
| 16 | Per-cylinder angle offsets for odd-fire engines (timing_offset_cylinder) | `integration/rusefi_config.txt` (2988)<br>`controllers/algo/engine_cylinder.cpp` (64) | Missing | cefi spaces TDCs evenly; ROADMAP lists odd-fire |
| 17 | Firing orders (37 in firing_order_e) | `controllers/math/firing_order.cpp` (294)<br>`controllers/algo/firing_order.h` (95) | Done | cefi firing_order[12] array: any order |
| 18 | Soft rev limit: timing retard and fuel added | `controllers/limp_manager.cpp` (437) | Partial | cefi soft_window/soft_retard; no fuel added |
| 19 | Launch / nitrous / torque-reduction / antilag / traction timing changes | `controllers/algo/ignition/ignition_state.cpp` (443) | Library (not wired) | cefi launch timing and nitrous retard only; step 7: ce_igx: launch retard, flat-shift retard, nitrous retard, antilag and traction control tables on the tune (the controllers themselves are not ported) |
| 20 | Flex-fuel timing | `controllers/algo/ignition/ignition_state.cpp` (443) | Done | flex_adv curve |
| 21 | Rotational idle (skip-fire idle) | `controllers/engine_cycle/rotational_idle.cpp` (120)<br>`controllers/engine_cycle/rotational_idle.h` (21)<br>`controllers/engine_cycle/rotational_idle.txt` (20) | Library (not wired) | step 7: ce_igx: rotationalIdleController_* on the tune |
| 22 | Ignition-on detection / ignition controller | `controllers/ignition_controller.cpp` (55)<br>`controllers/ignition_controller.h` (29) | Done | VIGN key sense |

## Idle

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Idle controller: phases, open loop vs CLT, closed-loop PID, cranking position + taper | `controllers/actuators/idle_thread.cpp` (592)<br>`controllers/actuators/idle_thread.h` (157)<br>`controllers/actuators/idle_state.txt` (52) | Library (not wired) | cefi has these (ce_aux.c); missing: rpm-dependent open loop, iacByTpsTaper, Lua adders; step 7: ce_ix on the tune (idle area, rusEFI's fields: phases, open loop, closed-loop PID industrial or CIC, timing PID) |
| 2 | Idle target rpm vs CLT, A/C and fan bumps | `controllers/actuators/idle_thread.cpp` (592) | Done | idle_target curve, idle_ac_add/fan_add/ac_rpm |
| 3 | Coasting / dashpot position | `controllers/actuators/idle_thread.cpp` (592) | Done | coast curve vs rpm |
| 4 | Long-term idle trim (LTIT) | `controllers/math/closed_loop_idle.cpp` (297)<br>`controllers/math/closed_loop_idle.h` (48)<br>`controllers/math/closed_loop_idle.txt` (6) | Missing |  |
| 5 | Idle hardware: single-wire PWM solenoid | `controllers/actuators/idle_hardware.cpp` (241)<br>`controllers/actuators/idle_hardware.h` (40) | Done |  |
| 6 | Idle hardware: two-wire (open/close) solenoid | `controllers/actuators/idle_hardware.cpp` (241) | N/A | not on Miatas |
| 7 | Idle hardware: stepper (step/dir) incl. position save | `hw_layer/stepper.cpp` (244)<br>`hw_layer/stepper.h` (119) | Missing | ROADMAP M5 |
| 8 | Idle hardware: stepper on two H-bridges | `hw_layer/stepper_dual_hbridge.cpp` (114) | Missing |  |
| 9 | Idle through the electronic throttle | `controllers/actuators/electronic_throttle.cpp` (1179) | Missing | needs ETB |

## VVT / VVL

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | VVT closed loop per cam (up to 4: intake/exhaust x 2 banks), target tables 1/2, offsets, activation delay, min CLT/rpm, invert | `controllers/actuators/vvt.cpp` (282)<br>`controllers/actuators/vvt.h` (85)<br>`controllers/actuators/vvt.txt` (7) | Library (not wired) | cefi one cam (NB2 OCV) PID, one 8x8 target; for rusEFI triggers ce_aux reads the position from ce_tcam (cam 1, offset vvt_cam_off1); step 7: ce_vx on the tune (auxPid1/2, vvtTable1/2) |
| 2 | Advanced VVT mode (duty and P-factor vs oil pressure / distance) | `controllers/actuators/vvt_advanced_engineConfiguration.txt` (10)<br>`controllers/actuators/vvt_advanced_tables.txt` (10) | Library (not wired) | step 7: ce_vx advanced mode on the tune |
| 3 | VVT cam position decoders | `controllers/trigger/trigger_central.cpp` (1456) | Partial | every rusEFI cam type except MAP V-twin and custom (ce_tcam.c); one cam input with a pin; see Trigger infrastructure |
| 4 | VVL (VTEC-style two-step) controller | `controllers/modules/vvl_controller` (148) | Library (not wired) | step 7: ce_vl on the tune |
| 5 | Harley automatic compression release (ACR) | `controllers/actuators/harley_acr.cpp` (116)<br>`controllers/actuators/harley_acr.h` (12) | Missing |  |

## Boost

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Boost control: open-loop table, closed-loop target + PID, min MAP/rpm/TPS, safe duty | `controllers/actuators/boost_control.cpp` (395)<br>`controllers/actuators/boost_control.h` (75)<br>`controllers/actuators/boost_control.txt` (28)<br>`controllers/actuators/boost_control_config.txt` (11)<br>`controllers/actuators/boost_control_engineConfiguration.txt` (6) | Library (not wired) | cefi open/closed loop 8x8 tables + PID; step 7: ce_bx on the tune (boost area, boostPid) |
| 2 | Boost blends (2 open-loop, 2 closed-loop) | `controllers/actuators/boost_control.cpp` (395) | Library (not wired) | step 7: ce_bx with ce_blend: the four boost blends of the blend area |
| 3 | CLT/IAT boost corrections and adders, gear-based open-loop adder | `controllers/actuators/boost_control.cpp` (395)<br>`controllers/actuators/boost_control.curves.ini` (31) | Library (not wired) | step 7: ce_bx: clt/iat boost curves and gearBasedOpenLoopBoostAdder on the tune |
| 4 | Electronic wastegate (DC motor + position sensor, etbWastegatePid) | `controllers/actuators/electronic_throttle.cpp` (1179) | Missing | needs the DC-motor/ETB layer |
| 5 | Overboost cut with hysteresis | `controllers/limp_manager.cpp` (437) | Done | boost_cut (no hysteresis setting) |

## Electronic throttle (ETB)

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | ETB controller: setpoint, PID + feed-forward bias curve, open-loop, duty output (500 Hz DcThread) | `controllers/actuators/electronic_throttle.cpp` (1179)<br>`controllers/actuators/electronic_throttle.h` (86)<br>`controllers/actuators/electronic_throttle_impl.h` (378)<br>`controllers/actuators/electronic_throttle.txt` (37) | Missing | N/A on miata-ecus (cable throttle); needed for Proteus/Hellen/uaEFI |
| 2 | Two throttles, dc_function_e (Throttle1/2, IdleValve, Wastegate, Gpio) | `controllers/actuators/dc_motors.cpp` (163)<br>`controllers/actuators/dc_motors.h` (96)<br>`controllers/actuators/dc_motors.txt` (10) | Missing |  |
| 3 | DC motor abstraction (two-wire, enable/disable pins) | `controllers/system/dc_motor.cpp` (109)<br>`controllers/system/dc_motor.h` (107) | Missing |  |
| 4 | Pedal-to-throttle table (rpm x pedal), throttle 2 trim table | `controllers/actuators/electronic_throttle.cpp` (1179) | Missing |  |
| 5 | ETB PID autotune, TPS/pedal auto-calibration, bench test | `controllers/actuators/electronic_throttle.cpp` (1179)<br>`console/binary/tunerstudio_calibration_channel.cpp` (45) | Missing |  |
| 6 | Jam detection, limp states, error blink codes | `controllers/actuators/electronic_throttle.cpp` (1179)<br>`controllers/limp_manager.h` (180) | Missing |  |
| 7 | ETB idle range, ETB rev limit, traction ETB drop, antilag ETB add, Lua adjustment | `controllers/actuators/electronic_throttle.cpp` (1179) | Missing |  |
| 8 | Redundant TPS / pedal sensors and Ford-style redundant TPS | `controllers/sensors/redundant_sensor.cpp` (41)<br>`controllers/sensors/redundant_sensor.h` (35)<br>`controllers/sensors/redundant_ford_tps.cpp` (53)<br>`controllers/sensors/redundant_ford_tps.h` (34)<br>`init/sensor/init_tps.cpp` (405) | Partial | redundant TPS / pedal and Ford TPS run in the sensor layer (`sens_en`, tests/test_sens.c); no ETB controller uses them |
| 9 | Throttle airflow model | `controllers/math/throttle_model.cpp` (159)<br>`controllers/math/throttle_model.h` (36)<br>`controllers/math/throttle_model.txt` (9) | Missing |  |
| 10 | SENT throttle position input (SentEtbType GM/Ford/custom) | `hw_layer/drivers/sent` (386) | Missing |  |

## GDI

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | High-pressure fuel pump control (cam-lobe timed spill valve, target table, PID, compensation, deadtime) | `controllers/engine_cycle/high_pressure_fuel_pump.cpp` (280)<br>`controllers/engine_cycle/high_pressure_fuel_pump.h` (101)<br>`controllers/engine_cycle/high_pressure_fuel_pump.txt` (20) | N/A | no GDI on cefi boards so far (ROADMAP M7) |
| 2 | MC33816 / PT2001 GDI injector driver (driver core lives in the libfirmware submodule, not in the checkout compared) | `hw_layer/mc33816.cpp` (287)<br>`hw_layer/mc33816.h` (10) | N/A | used by alphax-4K-GDI and microRusEFI builds (EFI_MC33816=TRUE) |
| 3 | External rusEFI GDI module over CAN (externalRusEfiGdiModule, GdiComms/GdiLimits limp reasons) | `controllers/limp_manager.cpp` (437)<br>`controllers/lua/examples/gdi4-communication.lua` (172)<br>`controllers/lua/examples/gdi8-pressure-input.lua` (28) | N/A |  |
| 4 | High fuel pressure sensor (analog, SENT GM type) | `init/sensor/init_fluid_pressure.cpp` (152) | N/A |  |

## Launch, traction, limits and protections

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Limp manager: allowed injection/ignition state with ClearReason set | `controllers/limp_manager.cpp` (437)<br>`controllers/limp_manager.h` (180) | Partial | cefi has fuel_cut/spark_cut flags with status bits; no reason codes, no ETB-limited states |
| 2 | Hard rev limit (fuel / spark / both) with hysteresis | `controllers/limp_manager.cpp` (437) | Done | rev_limit/rev_hyst/rev_cut |
| 3 | CLT-based rev limit curve | `controllers/limp_manager.cpp` (437) | Done | clt_rev 8 points |
| 4 | Oil pressure protection (min after start, min/max vs rpm with timeouts) | `controllers/limp_manager.cpp` (437) | Missing | no oil-pressure sensor in cefi |
| 5 | Injector duty-cycle protection (instant / sustained) | `controllers/limp_manager.cpp` (437) | Partial | cefi caps a pulse at 90 % of the cycle (ce_engine.c); rusEFI cuts fuel |
| 6 | Lambda (lean) protection with max-deviation table | `controllers/math/lambda_monitor.cpp` (127)<br>`controllers/math/lambda_monitor.h` (31)<br>`controllers/math/lambda_monitor.txt` (7) | Partial | cefi fixed deviation (lamp_dev), rpm/MAP/TPS window, TPS restore |
| 7 | Launch control (button/clutch/speed/brake/Lua activation, spark-cut ramp, fuel cut, fuel adder, smooth retard) | `controllers/algo/launch_control.cpp` (249)<br>`controllers/algo/launch_control.h` (71)<br>`controllers/algo/launch_control_state.txt` (22) | Partial | cefi clutch+speed+TPS, spark cut, fixed timing |
| 8 | Rolling launch | `controllers/modules/rolling_launch` (217) | Missing |  |
| 9 | Antilag (ALS) system | `controllers/algo/antilag_system.cpp` (117)<br>`controllers/algo/antilag_system.h` (33)<br>`controllers/algo/antilag_system_state.txt` (20) | Missing |  |
| 10 | Shift torque reduction / flat shift (tables by gear and time) | `controllers/algo/shift_torque_reduction_controller.cpp` (180)<br>`controllers/algo/shift_torque_reduction_controller.h` (26)<br>`controllers/algo/shift_torque_reduction_state.txt` (17) | Partial | cefi nls_rpm spark cut with clutch |
| 11 | Traction control (slip ratio -> ETB drop, timing drop, ignition skip) | `controllers/algo/launch_control.cpp` (249)<br>`controllers/algo/engine2.cpp` (239) | Missing | needs wheel speeds |
| 12 | Nitrous control (switch or Lua-gauge arming, rpm/TPS/CLT/MAP/AFR/VSS window) | `controllers/algo/nitrous_controller.cpp` (207)<br>`controllers/algo/nitrous_controller.h` (30)<br>`controllers/algo/nitrous_control_state.txt` (13) | Partial | cefi arming switch, TPS/rpm/CLT window, fuel + retard |
| 13 | Flood clear / cylinder cleanup | `controllers/limp_manager.cpp` (437) | Done | flood_tps |
| 14 | Kick-start cranking, stop request, phase-sync required for ignition | `controllers/limp_manager.cpp` (437) | Partial | kick-start cranking is done (step 6: `kickStartCranking`, ce_kick: both coils charged at the primary mark below 800 rpm and released a dwell later, normal spark off; host tests from rusEFI's own); not the stop request; cefi needs 720 sync for COP/sequential |
| 15 | Misfire detection (crank acceleration, adaptive threshold) | `controllers/algo/misfire_detection.cpp` (287)<br>`controllers/algo/misfire_detection.h` (88)<br>`controllers/algo/misfire_detection_state.txt` (16) | Done (library) | step 7: ce_misfire on the prot area (rusEFI's 12 fields, read in place), channels in 1104 - 1131; the per-tooth callback is not wired to the engine yet |
| 16 | Start/stop button and starter control | `controllers/start_stop.cpp` (129)<br>`controllers/start_stop.h` (21) | N/A | no starter output on miata-ecus |
| 17 | Engine state machine (idle/cruise/WOT/overrun states used by trims, DFCO, WOT) | `controllers/modules/engine_state_machine` (805) | Partial | cefi has stft regions but no shared state machine |
| 18 | Shutdown handling (stepper parking hook) | `controllers/shutdown_controller.cpp` (24)<br>`controllers/shutdown_controller.h` (59) | Done | main relay hold after key-off |

## Sensors (each type / driver)

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Sensor framework: SensorType registry (100+ types), functional/stored/proxy/redundant sensors, timeouts, sensor checker | `controllers/sensors/core` (938)<br>`controllers/sensors/sensor_type.h` (180)<br>`controllers/sensors/sensor_checker.cpp` (279)<br>`controllers/sensors/sensor_checker.h` (20)<br>`controllers/sensors/sensor_reader.h` (63)<br>`init/sensor/init_sensors.cpp` (208) | Partial | cefi: the rusEFI registry, converters, SensorChecker and presets run in the 1 kHz loop (`sens_en`, page 2 sensor area) beside the engine's own fixed sensors; `sens_use_*` swaps the engine's MAP/CLT/IAT/TPS/lambda/speed for the library's. Not yet the only path: the engine still reads its own readings by default, fast MAP and the digital shaft/turbo inputs are not wired |
| 2 | Converters: linear, resistance, thermistor (Steinhart-Hart), table, chain | `controllers/sensors/converters` (611) | Done | linear, resistance, thermistor (Steinhart-Hart, rusEFI's self test), table and chain converters run through the library on the firmware; checked against rusEFI's unit-test numbers |
| 3 | CLT thermistor | `init/sensor/init_thermistors.cpp` (163)<br>`controllers/sensors/thermistors.cpp` (63)<br>`controllers/sensors/thermistors.h` (27) | Done | cefi 16-point V->C curve; msq2cefi converts rusEFI 3-point data |
| 4 | IAT thermistor | `init/sensor/init_thermistors.cpp` (163) | Done | as CLT |
| 5 | Aux temperature 1/2, oil temperature, fuel temperature thermistors | `init/sensor/init_thermistors.cpp` (163) | Done | aux temperature 1/2, oil, fuel, ambient and compressor-discharge thermistors (`auxTempSensor1_*`, `oilTempSensor_*`, ...): three-point fields, any analog input, logged as `sens_*` channels |
| 6 | MAP analog with 16 preset sensor types (air_pressure_sensor_type_e) | `init/sensor/init_map.cpp` (151)<br>`controllers/sensors/impl/map.cpp` (137)<br>`controllers/sensors/impl/map.h` (30) | Done | all 16 `map_sensor_type` presets and custom (`map_sensor_*`, `mapLow/HighValueVoltage`), error detection limits; msq2cefi carries the numeric fields (psi converted), not the `*_hwChannel` / `*_adcChannel` pin names (set the channel numbers 1-10 by hand) |
| 7 | MAP sampling window per cylinder (map averaging), MapFast/MapSlow | `controllers/modules/map_averaging` (351) | Done | `ce_mapavg` (sens_en, isMapAveragingEnabled): start angle and window by rpm from the tune's four `map_sampling*` tables, per-cylinder window at each cylinder's TDC, min buffer and EMA, published as MapFast (MapSlow is the sensor layer's). The engine queues each window from the trigger tooth (`CE_OUT_MAPW`) and the fast ADC is the end of each ADC1 DMA scan (about 13 kHz; rusEFI's is faster). Deviations: the window end is timed at the start tooth's speed (rusEFI schedules it when the window opens); the cylinder TDCs are the engine's own; stored tunes read the switch as off. ISR hooks in `hw.c` are the part not run by any test (no hardware in the loop) |
| 8 | MAP 2 (second bank) | `init/sensor/init_map.cpp` (151) | Missing |  |
| 9 | Baro: dedicated analog sensor | `init/sensor/init_baro.cpp` (27) | Partial | `baroSensor_*` dedicated analog barometer is read and logged as `sens_baro`; the engine's baro correction still comes from MAP at standstill (no override yet) |
| 10 | Baro: LPS25 I2C pressure sensor | `hw_layer/sensors/lps25.cpp` (218)<br>`hw_layer/sensors/lps25.h` (91) | Missing |  |
| 11 | TPS 1/2 with primary/secondary redundancy, smoothing | `init/sensor/init_tps.cpp` (405)<br>`controllers/sensors/tps.cpp` (87)<br>`controllers/sensors/tps.h` (51)<br>`controllers/sensors/tps_smoothing.h` (39) | Done | TPS 1/2 primary and secondary, Ford redundant TPS, `tpsExpAverage*` smoothing and error limits (`tps1_1AdcChannel` ...); `sens_use_tps` feeds the engine |
| 12 | Accelerator pedal (primary/secondary) | `init/sensor/init_tps.cpp` (405) | Partial | pedal primary/secondary (`throttlePedal*`) read, redundancy checked and logged (`sens_pedal`, `sens_intent`); nothing consumes it until the ETB controller exists |
| 13 | Battery voltage, ignition key voltage | `init/sensor/init_vbatt.cpp` (44) | Done | vbat, vign |
| 14 | MAF sensor (voltage table) 1 and 2 | `init/sensor/init_maf.cpp` (99)<br>`controllers/sensors/impl/maf.cpp` (72) | Partial | one MAF |
| 15 | Analog wideband with preset types (BPSX, Innovate, 14Point7, PLX, AEM, custom), 2 channels, smoothing | `controllers/sensors/impl/ego.cpp` (103)<br>`controllers/sensors/impl/ego.h` (24)<br>`init/sensor/init_lambda.cpp` (77) | Done | BPSX, Innovate, 14Point7, PLX, AEM and custom presets, two channels, `egoValueShift`, smoothing (`afr_*`); `sens_use_lambda` feeds the engine's closed loops |
| 16 | rusEFI CAN wideband (lambda 1/2, heater, diag) | `controllers/can/rusefi_wideband.cpp` (448)<br>`controllers/can/rusefi_wideband.h` (47)<br>`controllers/sensors/wideband_state.txt` (18) | Partial | cefi one controller (wbo_idx 0..7), lambda/temp/status, ECU status frame |
| 17 | AEM X-series CAN lambda and EGT | `controllers/sensors/impl/AemXSeriesLambda.cpp` (295)<br>`controllers/sensors/impl/AemXSeriesLambda.h` (55)<br>`controllers/sensors/impl/AemXSeriesEgt.cpp` (26)<br>`controllers/sensors/impl/AemXSeriesEgt.h` (11) | Missing |  |
| 18 | Narrowband O2 closed loop | `controllers/sensors/impl/ego.cpp` (103) | N/A | not a rusEFI feature: ego.cpp is linear AFR only (cefi FEATURES.md lists it as a rusEFI feature "Not done"; docs vs source mismatch) |
| 19 | Flex fuel (frequency) sensor | `controllers/sensors/flex_sensor.cpp` (69)<br>`controllers/sensors/flex_sensor.h` (69)<br>`init/sensor/init_flex.cpp` (53) | Done |  |
| 20 | Frequency sensor base / vehicle speed (digital) | `controllers/sensors/frequency_sensor.cpp` (73)<br>`controllers/sensors/frequency_sensor.h` (38)<br>`init/sensor/init_vehicle_speed_sensor.cpp` (26)<br>`controllers/sensors/converters/vehicle_speed_converter.h` (23) | Done | vss_ppkm |
| 21 | Vehicle speed / rpm from CAN (BMW e46/e90, W202, Nissan 350, Hyundai PB, Honda Civic 9) | `controllers/can/can_vss.cpp` (230)<br>`controllers/can/can_vss.h` (15) | Missing |  |
| 22 | Wheel speeds / aux speed 1-2, wheel slip ratio | `init/sensor/init_aux_speed_sensor.cpp` (59) | Missing |  |
| 23 | Fluid pressures: oil, fuel low/high/injector, A/C, compressor discharge, throttle inlet (absolute/gauge/differential) | `init/sensor/init_fluid_pressure.cpp` (152) | Partial | oil, fuel low/high, A/C pressure and injector pressure read and logged; compressor-discharge and throttle-inlet pressure channels register but are not logged; no logic uses them |
| 24 | Fuel level (table) | `init/sensor/init_fuel_level.cpp` (22)<br>`controllers/sensors/converters/fuel_level_func.cpp` (68)<br>`controllers/sensors/converters/fuel_level_func.h` (24)<br>`controllers/sensors/core/fuel_level_sensor.cpp` (11)<br>`controllers/sensors/core/fuel_level_sensor.h` (16) | Done | `fuelLevel*` filter and 8-point table, any analog input, `sens_fuel_level` and a TunerStudio curve |
| 25 | EGT 1-8 (MAX31855/MAX31856 over SPI) | `init/sensor/init_egt.cpp` (54)<br>`hw_layer/sensors/max3185x.cpp` (577)<br>`hw_layer/sensors/max3185x.h` (17) | Missing |  |
| 26 | Aux linear 1-4, aux analog 1-8 | `init/sensor/init_aux.cpp` (62) | Partial | aux linear 1-4 and aux analog 1-8 configured (`auxLinear*`, `auxAnalogInputs`); only aux analog 1-2 are in the channel block |
| 27 | Input / output shaft speed, turbo speed | `init/sensor/init_input_shaft_speed_sensor.cpp` (29)<br>`init/sensor/init_output_shaft_speed_sensor.cpp` (26)<br>`init/sensor/init_turbocharger_speed_sensor.cpp` (24)<br>`controllers/sensors/converters/input_shaft_speed_converter.h` (9)<br>`controllers/sensors/converters/output_shaft_speed_converter.h` (14)<br>`controllers/sensors/converters/turbocharger_speed_converter.h` (17) | Partial | library translated and tested (ce_sensp); no input pins on the boards, so not wired |
| 28 | Range inputs 1-6 (gear selector) | `init/sensor/init_range.cpp` (45) | Missing | TCU |
| 29 | Gear detection from rpm/speed ratio | `controllers/modules/gear_detector` (307) | Done | `ce_gear` (sens_en, totalGearsCount > 0): ratio table in place, VSS or output shaft source, input shaft or rpm, slip, clutch (cefi's one clutch input as clutchDownPin; no clutch-up input); DetectedGear sensor, `detectedGear`, `gearboxRatio`, `transmissionSlip*` channels. The engine's rpm and, with the library's VSS off, its own speed reading stand in for the registry's Rpm and VehicleSpeed. rusEFI's criticalError on bad ratios is an error count (`sens_cfg_errors`), not a halt |
| 30 | CAN-received sensors (CanSensor) | `controllers/sensors/can_sensor.h` (102)<br>`init/sensor/init_can_sensors.cpp` (37) | Missing |  |
| 31 | Hella oil level sensor | `controllers/sensors/hella_oil_level.cpp` (119)<br>`controllers/sensors/hella_oil_level.h` (25) | Missing |  |
| 32 | IMU: on-board accelerometer (LIS302DL / LIS2DH12), CAN IMUs (VAG, Bosch MM5.10, MB) | `hw_layer/sensors/accelerometer.cpp` (316)<br>`hw_layer/sensors/accelerometer.h` (10)<br>`controllers/can/can_rx.cpp` (316) | Missing |  |
| 33 | GPS over UART (NMEA) | `hw_layer/sensors/gps_uart.cpp` (118)<br>`hw_layer/sensors/gps_uart.h` (22)<br>`controllers/algo/nmea.cpp` (313)<br>`controllers/algo/nmea.h` (58) | Missing |  |
| 34 | Bosch yaw-rate sensor | `hw_layer/sensors/yaw_rate_sensor.cpp` (31)<br>`hw_layer/sensors/yaw_rate_sensor.h` (12) | Missing |  |
| 35 | Saab CDM ion-sense module | `hw_layer/cdm_ion_sense.cpp` (83)<br>`hw_layer/cdm_ion_sense.h` (39) | Partial | `ce_ion` counts the pulses per engine cycle (rusEFI's CdmState, tested); no pin ISR: rusEFI marks cdmInputPin unused and to be removed in 2026, so it has no tune field or platform input here |
| 36 | Switch inputs: clutch up/down, brake, A/C request, launch/antilag/torque buttons, debounce | `hw_layer/debounce.cpp` (156)<br>`hw_layer/debounce.h` (50)<br>`hw_layer/signaldebounce.h` (40) | Partial | cefi A/C, clutch, nitrous switches with polarity |
| 37 | Sensor info printing / mocks (set_sensor_mock) | `controllers/sensors/sensor_info_printing.cpp` (105) | Missing |  |

## Actuators and outputs

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Output pins: modes (inverted/open drain), diagnostics, named outputs, injectors/coils/aux | `controllers/system/efi_gpio.cpp` (932)<br>`controllers/system/efi_gpio.h` (186)<br>`controllers/system/efi_output.cpp` (25)<br>`controllers/system/efi_output.h` (133)<br>`controllers/system/injection_gpio.cpp` (133)<br>`controllers/system/injection_gpio.h` (29) | Partial | cefi outputs assigned in the tune; no per-pin mode or driver diagnostics |
| 2 | Event scheduler (event queue, single timer executor, angle-based scheduling) | `controllers/system/timer/event_queue.cpp` (397)<br>`controllers/system/timer/event_queue.h` (73)<br>`controllers/system/timer/single_timer_executor.cpp` (213)<br>`controllers/system/timer/single_timer_executor.h` (37)<br>`controllers/system/timer/trigger_scheduler.cpp` (210)<br>`controllers/system/timer/trigger_scheduler.h` (50)<br>`controllers/system/timer/scheduler.h` (355) | Done | ce_sched.c queue + TIM2 |
| 3 | Fuel injection scheduling | `controllers/engine_cycle/fuel_schedule.cpp` (252)<br>`controllers/engine_cycle/main_trigger_callback.cpp` (282)<br>`controllers/engine_cycle/main_trigger_callback.h` (14) | Done |  |
| 4 | Software PWM generator (used by idle, boost, VVT, GPPWM, ...) | `controllers/system/timer/pwm_generator_logic.cpp` (565)<br>`controllers/system/timer/pwm_generator_logic.h` (250)<br>`controllers/system/timer/hardware_pwm.h` (24) | Done | cefi periph.c software PWM |
| 5 | Main relay | `controllers/actuators/main_relay.cpp` (35)<br>`controllers/actuators/main_relay.h` (13)<br>`controllers/actuators/main_relay.txt` (8) | Done | incl. hold after key-off |
| 6 | Fuel pump: relay prime, dual pump, PWM with pressure closed loop, relief | `controllers/modules/fuel_pump` (379) | Partial | cefi relay + prime |
| 7 | Radiator fans 1/2: hysteresis, PWM + soft start, A/C pressure modes, off at speed | `controllers/modules/fan_control` (661) | Partial | cefi on/off with hysteresis, A/C, CLT-failure |
| 8 | A/C compressor control (rpm/TPS/CLT limits, A/C pressure window, delay) | `controllers/actuators/ac_control.cpp` (115)<br>`controllers/actuators/ac_control.h` (22)<br>`controllers/actuators/ac_control.txt` (20) | Partial | no A/C pressure |
| 9 | Alternator control (target table rpm x load, PID, A/C adder) | `controllers/actuators/alternator_controller.cpp` (107)<br>`controllers/actuators/alternator_controller.h` (40) | Partial | cefi fixed target voltage + PID |
| 10 | Tachometer output (pulses per rev, duration or duty) | `controllers/modules/tachometer` (116) | Partial | cefi one pulse per spark |
| 11 | Check-engine light, MIL blink codes | `controllers/modules/check_engine_light` (157)<br>`controllers/modules/malfunction_indicator` (357) | Partial | cefi CEL output; no blink codes |
| 12 | GPPWM: 4 channels, 27+ axis sources, compare modes | `controllers/actuators/gppwm` (207)<br>`controllers/actuators/gppwm_channel_reader.cpp` (101)<br>`controllers/actuators/gppwm_channel_reader.h` (7) | Partial | cefi 2 channels, 5 axes |
| 13 | O2 heater output | `controllers/system/efi_gpio.h` (186) | Done |  |
| 14 | Speedometer output (GMT800 4000 ppm) | `controllers/gauges/speedometer.cpp` (72)<br>`controllers/gauges/speedometer.h` (7) | Missing |  |
| 15 | Aux valves (2 on/off valves per crank revolution) | `controllers/engine_cycle/aux_valves.cpp` (108)<br>`controllers/engine_cycle/aux_valves.h` (12) | Missing |  |
| 16 | Bench test (injectors, coils, relays, valves, GPPWM, VVT, aux, ETB, starter, speedo; TS and CAN triggered) | `controllers/bench_test.cpp` (1023)<br>`controllers/bench_test.h` (49) | Partial | cefi injectors/coils/tach + 10 aux pins |
| 17 | DAC outputs (on-chip DAC, MCP4728) | `hw_layer/drivers/dac.cpp` (106)<br>`hw_layer/drivers/dac.h` (62)<br>`hw_layer/drivers/mcp4728.cpp` (163)<br>`hw_layer/drivers/mcp4728.h` (39) | Missing |  |
| 18 | Transmission control (simple TCU, generic 4-speed, GM 4L6x, Ford 4R70W, button shift, gear controllers) | `controllers/tcu` (1219) | Missing |  |

## Knock

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Knock controller: per-cylinder retard, aggression/reapply rates, max retard table, knock fuel trim, min TPS | `controllers/engine_cycle/knock_controller.cpp` (257)<br>`controllers/engine_cycle/knock_logic.h` (51)<br>`controllers/engine_cycle/knock_controller.txt` (19) | Done (library) | step 7: ce_knockc on the tune (knock area, rusEFI's fields, tables read in place); runs in the slow tick with `enableSoftwareKnock`; not fed by a sensor and not applied to the ignition and the injection yet. cefi's own step/max/recover per cylinder (ce_knock.c, page-1 knock_*) stays beside it |
| 2 | Software knock: ADC3 sampling window, biquad band-pass, frequency from bore, noise vs rpm | `controllers/sensors/impl/software_knock.cpp` (316)<br>`controllers/sensors/impl/software_knock.h` (21) | Partial | step 7: the band-pass, the dB level and the sample count (ce_swknock, Q 3, the frequency from `knockFrequency` or `cylinderBore`) are done and tested; the ADC3 sampling window and the DMA are the platform's, not done. cefi's Goertzel path (ce_knock.c) is what runs |
| 3 | Two knock channels with cylinder-to-bank map, per-cylinder gain table | `integration/rusefi_config.txt` (2988) | Done (library) | step 7: `knockBankCyl1..12` and `knockGains1..12_table` on the tune, the controller reads them; no second sampling channel in the platform yet |
| 4 | Knock spectrogram (FFT) | `controllers/sensors/impl/fft/fft.h` (33) | Done (library) | step 7: ce_dsp (FFT, Blackman-Harris, the compressed 16-word spectrum, `m_knockSpectrum1..16`); the buffers (8 KB and 4 KB) are off on the F405 |
| 5 | Burst knock (TPS-rate based pre-emptive retard) | `controllers/modules/burst_knock` (97) | Done (library) | step 7: `ce_burst` on the ign2 area (`burstKnock*`, F32 as rusEFI); needs the throttle enrichment's delta, which is not in the engine yet |
| 6 | HIP9011 / TPIC8101 external knock chip | `hw_layer/sensors/hip9011.cpp` (697)<br>`hw_layer/sensors/hip9011.h` (20)<br>`hw_layer/sensors/hip9011_logic.cpp` (260)<br>`hw_layer/sensors/hip9011_logic.h` (182) | Missing |  |

## CAN (controllers/can)

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | CAN core: 3 buses, baud rates 33.3k-1M, TX queue, RX listeners, CAN category | `controllers/can/can.h` (134)<br>`controllers/can/can_rx.cpp` (316)<br>`controllers/can/can_rx.h` (16)<br>`controllers/can/can_tx.cpp` (206)<br>`controllers/can/can_listener.h` (65)<br>`hw_layer/drivers/can` (1430) | Partial | cefi one bus (CAN1 or CAN2), fixed baud, ce_can.c |
| 2 | rusEFI "verbose" broadcast (rusEFI_CAN_verbose.dbc) | `controllers/can/can_verbose.cpp` (280)<br>`controllers/can/rusEFI_CAN_verbose.dbc` (186) | Done | 12 frames from can_base at 20 Hz |
| 3 | OBD-II mode 01 PIDs (17 PIDs incl. MAF, fuel rate, fuel/air ratio, oil temp, STFT bank 2, monitor status) | `controllers/can/obd2.cpp` (227)<br>`controllers/can/obd2.h` (61) | Partial | cefi 11 PIDs (load, CLT, STFT1, MAP, rpm, speed, timing, IAT, TPS, voltage, ethanol) |
| 4 | UDS / ISO-TP (identity 0x22 F1A4, multi-frame transport) | `controllers/can/uds.cpp` (28)<br>`controllers/can/uds.h` (8)<br>`controllers/can/isotp` (954) | Missing |  |
| 5 | TunerStudio over CAN | `console/binary/serial_can.cpp` (125)<br>`console/binary/serial_can.h` (70)<br>`console/binary/ts_can_channel.cpp` (125) | Missing |  |
| 6 | CAN sniffer and SLCAN frame format | `controllers/can/can_sniffer.cpp` (406)<br>`controllers/can/can_sniffer.h` (85)<br>`controllers/can/can_sniffer.txt` (9)<br>`controllers/can/slcan_frame.h` (47) | Missing |  |
| 7 | Dash: BMW E46 | `controllers/can/can_dash.cpp` (684)<br>`controllers/can/can_bmw.h` (70) | Missing | can_nbc_e CAN_BUS_BMW_E46 |
| 8 | Dash: BMW E90 | `controllers/can/can_dash.cpp` (684) | Missing | CAN_BUS_BMW_E90 |
| 9 | Dash: Haltech protocol (+ DBC) | `controllers/can/can_dash_haltech.cpp` (572)<br>`controllers/can/can_dash_haltech.h` (7)<br>`controllers/can/can_dash_haltech.dbc` (422) | Missing | CAN_BUS_Haltech |
| 10 | Dash: Fiat | `controllers/can/can_dash.cpp` (684) | Missing | CAN_BUS_NBC_FIAT |
| 11 | Dash: VAG (PQ) and VAG MQB | `controllers/can/can_dash.cpp` (684)<br>`controllers/can/can_vag.h` (41) | Missing | CAN_BUS_NBC_VAG, CAN_BUS_MQB |
| 12 | Dash: Mazda RX-8 | `controllers/can/can_dash.cpp` (684) | Missing | CAN_BUS_MAZDA_RX8 |
| 13 | Dash: Mercedes W202 C180 | `controllers/can/can_dash.cpp` (684) | Missing | CAN_BUS_W202_C180 |
| 14 | Dash: Nissan VQ (350Z) | `controllers/can/can_dash_nissan.cpp` (89)<br>`controllers/can/can_dash_nissan.h` (5) | Missing | CAN_BUS_NISSAN_VQ |
| 15 | Dash: Hyundai Genesis Coupe | `controllers/can/can_dash.cpp` (684) | Missing | CAN_BUS_GENESIS_COUPE |
| 16 | Dash: Honda K | `controllers/can/can_dash_honda.cpp` (188)<br>`controllers/can/can_dash_honda.h` (10) | Missing | CAN_BUS_HONDA_K |
| 17 | Dash: AiM (0x5F0-0x5F7) | `controllers/can/can_dash.cpp` (684) | Missing | CAN_AIM_DASH |
| 18 | Dash: MegaSquirt simple broadcast (0x5EC-style ms1512..1516) | `controllers/can/can_dash_ms.cpp` (133)<br>`controllers/can/can_dash_ms.h` (6) | Missing | CAN_BUS_MS_SIMPLE_BROADCAST |
| 19 | rusEFI wideband protocol incl. set index/sensitivity, ping, restart, firmware update over CAN | `controllers/can/rusefi_wideband.cpp` (448) | Partial | cefi: data + ECU status; update via UART ROM bootloader instead |
| 20 | CAN GPIO expander: MS IO box (DRT/MS protocols) | `hw_layer/drivers/gpio/can_gpio_msiobox.cpp` (624)<br>`hw_layer/drivers/gpio/can_gpio_msiobox.h` (15) | Missing |  |
| 21 | CAN bench test / QC protocol and dynamic outputs (Hellen QC fixtures) | `controllers/can/can_bench_test.cpp` (402)<br>`controllers/can/can_bench_test.h` (14)<br>`controllers/can/qc_dynamic_outputs.cpp` (113)<br>`controllers/can/qc_dynamic_outputs.h` (23) | Missing |  |
| 22 | Lua CAN RX/TX, filters | `controllers/lua/lua_can_rx.cpp` (209)<br>`controllers/lua/can_filter.cpp` (44)<br>`controllers/lua/can_filter.h` (26) | Partial | src/lua: txCan on bus 1, canRxAdd(Mask) with 48 filters and a 32-frame ring, enableCanRxWorkaround, getCanRxDropped; bus 2 frames are dropped and counted |
| 23 | CAN mocks for tests | `controllers/can/can_mocks.h` (89) | N/A | unit tests |

## Serial, TunerStudio, console, binary protocol

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | TS msEnvelope framing and core commands Q S F O R C B k Z (incl. reboot / DFU) | `console/binary/tunerstudio.cpp` (1368)<br>`console/binary/tunerstudio.h` (120)<br>`console/binary/tunerstudio_io.cpp` (161)<br>`console/binary/tunerstudio_io.h` (160)<br>`console/binary/tunerstudio_impl.h` (47)<br>`integration/ts_protocol.txt` (197) | Done | ce_ts.c |
| 2 | TS extra commands: 'A' all outputs, 'V' version, 'e' config error, '4' outputs size, '9' scattered get, 'G'/'E' text + execute, 'z' online, '(' read32, 'L' bootloader query, 't' test, 'l' logger switch, 'j' board, '_'/'b' perf trace, '>' simulate CAN, '8' composite | `console/binary/tunerstudio.cpp` (1368)<br>`console/binary/tunerstudio_commands.cpp` (62) | Partial | step 6 (tslog): A, V, e, 9, (, K, G, E, T/t, L, j, l (1, 2, 3, 7), 8 are answered, 'O' and 'A' without arguments give the whole block, an unknown command drops sync, replies up to 2048 bytes, error counters; left: '_', 'b', '>', '4', 'z' (answered 0x83) |
| 3 | Several tune pages (main, LTFT, second tables, Lua script) and extra flash pages | `controllers/extra_flash_pages.cpp` (149)<br>`controllers/extra_flash_pages.h` (110)<br>`integration/config_page_2.txt` (4)<br>`integration/config_page_3.txt` (5)<br>`integration/config_page_5.txt` (8) | Partial | cefi: rusEFI's page identifiers (0x0000 main, 0x0300 second tables, 0x0400 Lua) and cefi's second settings page 0x0500 (26 KB in per-area ranges, docs/TUNE_LAYOUT.md); the second tables are rusEFI's `page4_s` byte for byte (`CEF4`, defaults copied from the primary tables, `secondVe*`, `secondIgnition*`, `torque*`; the blend tables are in the `blend` area, 14 `blend_table_s`). The scatter offsets page (0x0100, step 6) is held by ce_ts (256 bytes, never stored); the LTFT page (0x0200) is in the page table with size 0 until its port; stored tunes carry a revision (docs/TUNE_LAYOUT.md, "Step 4d"); the differences are listed under "Tune pages and the page table" below. The libraries that read the second tables arrive with fuel2 and ignidle |
| 4 | Tune layout (rusefi_config.txt) + generated .ini | `integration/rusefi_config.txt` (2988)<br>`integration/rusefi_config_shared.txt` (285) | N/A | cefi keeps its own layout (ce_cfg.h X-macros, tools/mkini.c); rusEFI tunes converted by tools/msq2cefi.c |
| 5 | Output channels (output_channels.txt) and live-data structures (LiveData.yaml, live_data.cpp) | `console/binary/output_channels.txt` (496)<br>`console/binary/live_data.cpp` (384)<br>`console/binary/live_data.h` (9)<br>`integration/LiveData.yaml` (362) | Partial | cefi 50 channels / 100 bytes |
| 6 | Serial ports: USB CDC | `hw_layer/ports/stm32/serial_over_usb` (965)<br>`console/usb_console.cpp` (66) | Done | cefi own USB stack (usb.c) |
| 7 | Serial ports: UART (DMA) for TS | `console/binary/tunerstudio_io_serial.cpp` (82)<br>`console/binary/tunerstudio_io_serial_ports.cpp` (119)<br>`console/connector_uart_dma.cpp` (83)<br>`console/connector_uart_dma.h` (42) | Missing | cefi UART only for wideband flashing |
| 8 | Bluetooth module setup (HC-05/06 etc.) | `console/binary/bluetooth.cpp` (366)<br>`console/binary/bluetooth.h` (52) | Missing |  |
| 9 | WiFi console (ATWINC1500) and WiFi firmware updater | `console/wifi_console.cpp` (234)<br>`console/wifi_firmware_updater.cpp` (191)<br>`hw_layer/atwinc1500` (188) | Missing |  |
| 10 | Ethernet console (lwIP) | `controllers/modules/ethernet_console` (183)<br>`console/lwipopts.h` (89) | Missing |  |
| 11 | Text console: command registry, set/get, status loop, settings commands | `console/eficonsole.cpp` (287)<br>`console/eficonsole.h` (22)<br>`console/console_io.cpp` (51)<br>`util/cli_registry.cpp` (406)<br>`util/cli_registry.h` (125)<br>`console/status_loop.cpp` (810)<br>`controllers/settings.cpp` (780)<br>`controllers/settings.h` (27) | Missing |  |
| 12 | Calibration channel (ETB/TPS autocal results to TS) | `console/binary/tunerstudio_calibration_channel.cpp` (45)<br>`console/binary/tunerstudio_calibration_channel.h` (10) | Missing |  |
| 13 | Signature / version | `console/binary/signature.cpp` (31)<br>`console/binary/signature.h` (12) | Done |  |
| 14 | Engine sniffer (wave chart) | `development/engine_sniffer.cpp` (280)<br>`development/engine_sniffer.h` (104) | Missing |  |
| 15 | Logic analyzer inputs | `development/logic_analyzer.cpp` (234)<br>`development/logic_analyzer.h` (25) | Missing |  |
| 16 | Performance trace | `development/perf_trace.cpp` (157)<br>`development/perf_trace.h` (129) | Missing | cefi measures with ./build.sh bench on QEMU instead |
| 17 | K-line (Honda SEFMJ protocol) | `hw_layer/kline.cpp` (225)<br>`hw_layer/kline.h` (24) | Missing |  |
| 18 | BEAN (Toyota body bus) encoder/decoder | `controllers/algo/bean` (265) | Missing |  |
| 19 | VIN / configuration wizard | `controllers/modules/configuration_wizard` (84) | Missing |  |
| 20 | Dynoview (virtual dyno), torque estimator | `controllers/algo/dynoview.cpp` (179)<br>`controllers/algo/dynoview.h` (96)<br>`controllers/math/torque_estimator.cpp` (49)<br>`controllers/math/torque_estimator.h` (10)<br>`controllers/math/torque_model.h` (24) | Missing |  |

## Logging (SD, MLG, tooth logger, composite)

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | MLG v2 binary log | `console/binary_mlg_log` (645) | Done | ce_mlg.c, same header sizes (MLQ_HEADER_SIZE 24, field 89) |
| 2 | Log field list (log_fields_generated.h) | `console/binary/generated/log_fields_generated.h` (1080) | Partial | cefi logs its 50 output channels |
| 3 | SD card: SPI/SDIO, FatFS, file naming, mount/unmount/format from TS | `hw_layer/mmc_card.cpp` (1568)<br>`hw_layer/mmc_card.h` (63)<br>`hw_layer/mmc_card_util.cpp` (74)<br>`hw_layer/mmc_card_util.h` (8)<br>`hw_layer/sd_card_access.h` (18)<br>`hw_layer/sd_log_file_extension.h` (27) | Partial | cefi SPI + own FAT32 writer (ce_fat.c), new file per power-up; no SDIO, no format/delete | Step 7: the manager (ce_sdm: mount, the PC / ECU switch, format, report files, past codes, storage files) and the split-phase file system are libraries with their tune bits (`isSdCardEnabled`, `alwaysWriteSdCard`); the platform driver is not written.
| 4 | FatFS (vendored ChaN FatFs, with ffunicode tables) | `ext/FatFS` (24376) | Done (library) | step 7: ce_fs (FAT16 and FAT32, long names, delete, format, label); no exFAT, FAT12 or non-ASCII names; not linked yet |
| 5 | SD logger modes: tooth bin, tooth CSV, DTC freeze frame | `controllers/algo/rusefi_enums.h` (999) | Partial | step 6: tooth bin and tooth CSV (`sdLoggerMode`, ce_mlg.c tooth writer on the tooth logger); not the DTC freeze frame mode | Step 7: the writers (ce_sdw: `re_<n>.mlg`, `.teeth`, `.teethbin`, `index.txt`, DTC freeze frames) are libraries, not wired.
| 6 | SD log start/stop button | `controllers/modules/sd_log_trigger` (128) | Partial | step 6: conditional logging (`sdCardConditionalLogging`, start / stop rpm, delay, TPS, MAP, speed: ce_logtrig_update) is done; the button (`sdLogTriggerPin`) is a tune field but not wired to a pin |
| 7 | Tooth logger (TS tooth log) and composite logger | `console/binary/tooth_logger.cpp` (617)<br>`console/binary/tooth_logger.h` (190)<br>`console/binary/tooth_logger_buffer.cpp` (263)<br>`console/binary/tooth_logger_buffer.h` (144) | Partial | step 6: the tooth and composite logger (TS 'l' and '8', the SD modes) in the big buffer, 2 x 4024 bytes; sync changes and stall drops are logged, the 64-bit time survives a long idle; not checked against a real TunerStudio; the TDC mark is up to one tooth late |
| 8 | Trigger scope (analog trigger capture to TS) | `console/binary/trigger_scope.cpp` (127)<br>`console/binary/trigger_scope.h` (7) | Partial | step 6: the library (ce_tscope.c, samples in the big buffer, rusEFI's own tests) and the `triggerScopeReady` channel; the platform's ADC capture and the TS command are not wired |
| 9 | USB mass storage (SD over USB, compressed ramdisk with .ini) | `hw_layer/mass_storage` (17785) | Missing | ramdisk_image_compressed.h is 16516 lines of data |
| 10 | Text logging buffer, datalogging | `util/loggingcentral.cpp` (252)<br>`util/loggingcentral.h` (84)<br>`util/datalogging.cpp` (141)<br>`util/datalogging.h` (79) | Missing |  |
| 11 | RTC time for log names | `hw_layer/rtc_helper.cpp` (168)<br>`hw_layer/rtc_helper.h` (26) | N/A | cefi docs: no RTC on the boards so far; log files carry a fixed date |
| 12 | DTC manager, OBD error codes, past codes, malfunction central | `controllers/modules/dtc_manager` (527)<br>`controllers/algo/obd_error_codes.h` (2203)<br>`controllers/gauges/past_codes.cpp` (131)<br>`controllers/gauges/past_codes.h` (35)<br>`controllers/gauges/malfunction_central.cpp` (222)<br>`controllers/gauges/malfunction_central.h` (110)<br>`hw_layer/past_codes_storage.cpp` (75) | Partial | step 7: ce_dtc (warning store, past codes, MIL blink codes, DTC manager state machine, the whole ObdCode enum in ce_obd.h) in the engine; `warningPeriod` on the tune, channels `warningCounter`, `lastErrorCode`, `recentErrorCode1..8`; no producer calls `ce_dtc_warning` yet except misfire (library), the lamp pin and the SD writer are not wired |
| 13 | Error handling: fatal/critical errors, hard-fault capture, backup RAM report | `controllers/core/error_handling.cpp` (890)<br>`controllers/core/error_handling.h` (239)<br>`hw_layer/main_hardfault.c` (154)<br>`hw_layer/backup_ram.h` (68) | Partial | cefi safe outputs + watchdog; no fault report |
| 14 | Histograms | `util/histogram.cpp` (168)<br>`util/histogram.h` (42) | Missing |  |

## Lua (runtime and the bindings surface)

cefi status per row below. Lua is built into every firmware (src/lua: the interpreter, Lua 5.4.8 as rusEFI builds it, and the bindings; docs/TUNE_LAYOUT.md has the memory plan). The binding names are every `hooks.add("...")` / `lua_register(..., "...")` in controllers/lua/*.cpp (103 functions), the classes registered in lua_class_adapters.cpp, and the two script callbacks.

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Bindings: Sensors and inputs (25): getSensor, getSensorByIndex, getSensorRaw, hasSensor, getAuxAnalog, getAuxDigital, getDigital, readPin, getSentValue, getSentValues, vin, getAirmass, getEngineState, getEtbTarget, getTorque, getTimeSinceAcToggleMs, getTimeSinceTriggerEventMs, getConsumedGrams, getConsumedGramsRemainder, getConsumptionGramPerSecond, getFan, getFan2, getAcRelay, getGpPwm, getOutput | `controllers/lua/lua_hooks.cpp` (1245)<br>`controllers/lua/lua_hooks_util.cpp` (139)<br>`controllers/lua/lua_hooks_ext.cpp` (16) | Partial | src/lua (ce_lua_hooks.c, ce_lua_eng.c): every binding is registered. Sensors are the core sensor registry (CE_ST_*, rusEFI order and names): the engine gives Clt, Iat, Rpm, Map, Maf, Tps1, Lambda1, IdlePosition, FuelEthanolPercent, BatteryVoltage, BarometricPressure, VehicleSpeed, IgnKeyVoltage, AuxAnalog1-3 and LuaGauge1-8; the others are nil unless a script makes them (Sensor.new). getAuxDigital reads the A/C, clutch and nitrous switches by luaDigitalInputPins 1-3. readPin, getSentValue(s), getTorque and the fuel-consumption values are stubs |
| 2 | Bindings: Fuel and ignition overrides (12): setFuelAdd, setFuelMult, setFuelDisabled, setTimingAdd, setTimingMult, setIgnDisabled, setSparkSkipRatio, setSparkHardSkipRatio, setAccelEnrichment, setAirmass, setDfcoDisabled, setEngineTorque | `controllers/lua/lua_hooks.cpp` (1245)<br>`controllers/lua/lua_hooks_util.cpp` (139)<br>`controllers/lua/lua_hooks_ext.cpp` (16) | Partial | setFuelAdd/Mult, setTimingAdd/Mult, setFuelDisabled and setIgnDisabled act on the targets (ce_lua_eng_apply); the others are stored in the script environment for the code that owns the function (spark skip, setAirmass, DFCO, accel enrichment, torque) |
| 3 | Bindings: Idle, ETB, boost overrides (9): setIdleAdd, setIdleRpm, setEtbAdd, setEtbDisabled, setEwgAdd, restartEtb, setBoostDutyAdd, setBoostTargetAdd, setBoostTargetMult | `controllers/lua/lua_hooks.cpp` (1245)<br>`controllers/lua/lua_hooks_util.cpp` (139)<br>`controllers/lua/lua_hooks_ext.cpp` (16) | Partial | stored for the idle, ETB and boost libraries, which are not merged yet |
| 4 | Bindings: Driver/vehicle state inputs (12): setAcDisabled, setAcRequestState, setBrakePedalState, setClutchDownState, setClutchUpState, setLaunchTrigger, setRollingLaunchTrigger, setRollingIdleTrigger, setTorqueReductionState, setParkNeutral, setDashLight, setLuaGauge | `controllers/lua/lua_hooks.cpp` (1245)<br>`controllers/lua/lua_hooks_util.cpp` (139)<br>`controllers/lua/lua_hooks_ext.cpp` (16) | Partial | stored for the A/C, clutch, brake, launch and torque-reduction code, which cefi does not use them in yet |
| 5 | Bindings: Engine/ECU control (10): startCrankingEngine, stopEngine, isEngineStopRequested, selfStimulateRPM, isFirmwareError, hasCriticalReportFile, mcu_standby, hellenEnablePower, hellenDisablePower, resetOdometer | `controllers/lua/lua_hooks.cpp` (1245)<br>`controllers/lua/lua_hooks_util.cpp` (139)<br>`controllers/lua/lua_hooks_ext.cpp` (16) | Partial | stopEngine is a 3 s fuel cut as rusEFI (engineShutDownPeriod, a tune field); isEngineStopRequested, resetOdometer; startCrankingEngine, selfStimulateRPM and the hellen power hooks are stored |
| 6 | Bindings: PWM, DAC, I2C DAC outputs (8): startPwm, setPwmDuty, setPwmFreq, setDacVoltage, initI2cDac, setI2cDac, setI2cDacChannels, setI2cDacVoltage | `controllers/lua/lua_hooks.cpp` (1245)<br>`controllers/lua/lua_hooks_util.cpp` (139)<br>`controllers/lua/lua_hooks_ext.cpp` (16) | Partial | startPwm and the DAC calls are stored (luaOutputPins is a tune field); the firmware does not drive the outputs yet |
| 7 | Bindings: CAN (11): txCan, canRxAdd, canRxAddMask, canSetBaud, canSetListenMode, enableCanTx, enableCanRxWorkaround, disableExtendedCanBroadcast, getCanBaudRate, getCanRxDropped, crc8_j1850 | `controllers/lua/lua_hooks.cpp` (1245)<br>`controllers/lua/lua_hooks_util.cpp` (139)<br>`controllers/lua/lua_hooks_ext.cpp` (16) | Partial | txCan, canRxAdd(Mask), enableCanTx, getCanRxDropped, crc8_j1850 and the enableCanRxWorkaround / disableExtendedCanBroadcast tune bits work on bus 1; bus 2 frames are dropped and counted; canSetBaud and canSetListenMode are stored; getCanBaudRate answers rusEFI's default until the CAN port declares canBaudRate |
| 8 | Bindings: Tune access: settings, script curves/tables, any config field by name (10): findSetting, findCurveIndex, findTableIndex, curve, table3d, getCalibration, setCalibration, getGlobalConfigurationVersion, getTsButtonCount, secondsSinceTsActivity | `controllers/lua/lua_hooks.cpp` (1245)<br>`controllers/lua/lua_hooks_util.cpp` (139)<br>`controllers/lua/lua_hooks_ext.cpp` (16) | Partial | findSetting, findCurveIndex, findTableIndex, curve, table3d read the tune in place (scriptSetting, scriptCurve1-6, scriptTable1-4 and their names); getCalibration/setCalibration go through ce_tune_find/get/set by the tune's field names (rusEFI names for fields that came from rusEFI, no dotted names); getTsButtonCount and secondsSinceTsActivity answer 0 |
| 9 | Bindings: Utilities and timing (6): print, interpolate, random, getNowSeconds, advanceTimeUs, setTickRate | `controllers/lua/lua_hooks.cpp` (1245)<br>`controllers/lua/lua_hooks_util.cpp` (139)<br>`controllers/lua/lua_hooks_ext.cpp` (16) | Done | print goes to a four-line ring (a channel or a debugger reads it), the rest as rusEFI; random is the shared TinyMT32 |
| 10 | Classes: Timer(reset, getElapsedSeconds), Sensor(set, setRedundant, setTimeout, invalidate), Biquad(filter, configureLowpass), Pid(get, setOffset, reset), IndustrialPid(get, setOffset, setDerivativeFilterLoss, setAntiwindupFreq, reset), SignalDebounce(set, get) | `controllers/lua/lua_class_adapters.cpp` (207)<br>`controllers/lua/lua_pid.h` (110)<br>`controllers/lua/lua_biquad.h` (23) | Done | Timer, Sensor, Biquad (the shared ce_biquad), Pid, IndustrialPid and SignalDebounce, with rusEFI's tests; Pid keeps a private copy until the shared ce_fpid exists |
| 11 | Script callbacks onTick (setTickRate) and onCanRx | `controllers/lua/lua.cpp` (557)<br>`controllers/lua/lua_can_rx.cpp` (209) | Done | onTick and onCanRx run on a coroutine in time slices of the 1 ms loop (400 us each by default) where rusEFI runs a thread |
| 12 | Runtime: script thread, heap allocator, reset/reload, error handling, lazy native-hook registry | `controllers/lua/lua.cpp` (557)<br>`controllers/lua/lua.hpp` (9)<br>`controllers/lua/lua_heap.cpp` (299)<br>`controllers/lua/lua_heap.h` (10)<br>`controllers/lua/luaconf.h` (590)<br>`controllers/lua/lua_hooks_registry.cpp` (187)<br>`controllers/lua/lua_hooks_registry.h` (33)<br>`controllers/lua/rusefi_lua.h` (86)<br>`controllers/lua/lua_lib.h` (188)<br>`controllers/lua/script_impl.cpp` (89)<br>`controllers/lua/script_impl.h` (23) | Partial | no thread: ce_lua_poll in the main loop; heap is the linker's leftover in two regions (SRAM, then CCM) as rusEFI's lua_heap.cpp, first fit; luareset starts the script from page 3 at rpm 0; the lazy native-hook registry is not translated; LUAI_MAXCCALLS 32 (a script nested deeper than about 20 levels fails to load) on a 12 KB stack with an MPU guard |
| 13 | Script storage page and script curves/tables/settings in the tune | `controllers/lua/lua_config_page.cpp` (85)<br>`controllers/lua/lua_config_page.h` (31) | Done | luaScript is page 3 (rusEFI page5_s, wire id 0x0400), read from its flash record on the F405 and edited in the big buffer; scriptSetting, scriptCurve1-6, scriptTable1-4, their names, luaOutputPins, luaDigitalInputPins(+Modes), auxAnalogInputs, vinNumber and engineShutDownPeriod are page-2 fields with rusEFI's names and storage types; a preset or factory reset empties the script as an edit that a burn stores |
| 14 | Generated value lookup (get/set any tune or output field by name hash) | `controllers/lua/value_lookup.cpp` (37)<br>`controllers/lua/value_lookup.h` (53)<br>`controllers/lua/generated` (13765) | Partial | by the tune's own field names (ce_tune_find) and output channel names (cefi's, in the units the tuner shows); rusEFI's generated hash lookup and its dotted names do not exist |
| 15 | Example scripts (cluster, BCM, TCU, ALS, DBW, GDI, dash, ...) | `controllers/lua/examples` (4256) | Missing | evidence for which jobs data-defined CAN must cover |

## Bootloader, OpenBLT, updates

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | OpenBLT bootloader on ChibiOS (USB and CAN transports, flash, NVM) | `bootloader` (1257) | Missing | cefi flashes with ST DFU (dfu-util) and replaces OpenBLT on Proteus (README) |
| 2 | OpenBLT glue in the firmware (hooks, shared params, USB bulk, netdev, LEDs) | `hw_layer/openblt` (3510) | Missing |  |
| 3 | Reboot to DFU from TS / console | `controllers/engine_controller_misc.cpp` (92) | Done | CE_SYS_DFU |
| 4 | Reboot to OpenBLT, TS bootloader query | `integration/ts_protocol.txt` (197) | Missing |  |
| 5 | OpenBLT CAN frame detection in normal firmware | `controllers/can/can_rx.cpp` (316) | Missing |  |
| 6 | Wideband controller firmware update | `controllers/can/rusefi_wideband.cpp` (448) | Partial | cefi ce_wbf.c: UART to the F103 ROM bootloader on miata-ecus; rusEFI: over CAN to the wideband bootloader, also from file |
| 7 | WiFi firmware updater | `console/wifi_firmware_updater.cpp` (191) | Missing |  |
| 8 | Flash helper scripts (DFU, OpenOCD, CAN, UART, net) | `flash_can.sh` (29)<br>`flash_dfu.sh` (17)<br>`flash_uart.sh` (13)<br>`flash_usb.sh` (15)<br>`flash_net.sh` (17) | N/A | cefi: any tool that writes the .bin |

## Hardware drivers (hw_layer/drivers and hw_layer)

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Smart GPIO chip framework (gpiochips core, protected outputs) | `hw_layer/drivers/gpio/core.cpp` (536)<br>`hw_layer/drivers/gpio/gpio_ext.h` (72)<br>`hw_layer/drivers/gpio/protected_gpio.cpp` (157)<br>`hw_layer/drivers/gpio/protected_gpio.h` (16)<br>`hw_layer/smart_gpio.cpp` (429)<br>`hw_layer/smart_gpio.h` (57) | Missing |  |
| 2 | TLE8888 (microRusEFI: injectors, coils, watchdogs) | `hw_layer/drivers/gpio/tle8888.cpp` (1306)<br>`hw_layer/drivers/gpio/tle8888.h` (86) | Missing | board: microrusefi |
| 3 | L9779 (m74_9) | `hw_layer/drivers/gpio/l9779.cpp` (1463)<br>`hw_layer/drivers/gpio/l9779.h` (50)<br>`hw_layer/drivers/gpio/l9779_spi.h` (290)<br>`hw_layer/drivers/gpio/l9779_startup.h` (42) | Missing |  |
| 4 | MC33810 (ignition pre-driver: hellen154hyundai_f7, subaru_eg33, f407-discovery) | `hw_layer/drivers/gpio/mc33810.cpp` (963)<br>`hw_layer/drivers/gpio/mc33810.h` (164) | Missing |  |
| 5 | TLE9104 (alphax-4K-GDI, alphax-gold, alphax-silver) | `hw_layer/drivers/gpio/tle9104.cpp` (583)<br>`hw_layer/drivers/gpio/tle9104.h` (54) | Missing |  |
| 6 | TLE9201 H-bridge (ETB on Proteus, Hellen, alphax, MRE) | `hw_layer/drivers/gpio/tle9201.cpp` (320)<br>`hw_layer/drivers/gpio/tle9201.h` (37) | Missing |  |
| 7 | H-bridge as GPIO | `hw_layer/drivers/gpio/hbridge_gpio.cpp` (117)<br>`hw_layer/drivers/gpio/hbridge_gpio.h` (9) | Missing |  |
| 8 | TLE6240 (subaru_eg33) | `hw_layer/drivers/gpio/tle6240.cpp` (503)<br>`hw_layer/drivers/gpio/tle6240.h` (36) | Missing |  |
| 9 | MC33972 switch input (subaru_eg33) | `hw_layer/drivers/gpio/mc33972.cpp` (449)<br>`hw_layer/drivers/gpio/mc33972.h` (27) | Missing |  |
| 10 | DRV8860 | `hw_layer/drivers/gpio/drv8860.cpp` (277)<br>`hw_layer/drivers/gpio/drv8860.h` (33) | Missing |  |
| 11 | PCA9685 I2C PWM | `hw_layer/drivers/gpio/pca9685.cpp` (487)<br>`hw_layer/drivers/gpio/pca9685.h` (23) | Missing |  |
| 12 | MS IO box over CAN | `hw_layer/drivers/gpio/can_gpio_msiobox.cpp` (624)<br>`hw_layer/drivers/gpio/can_gpio_msiobox.h` (15) | Missing |  |
| 13 | External ADC: ADS1015 | `hw_layer/drivers/adc/ads1015.cpp` (79)<br>`hw_layer/drivers/adc/ads1015.h` (18) | Missing |  |
| 14 | External ADC: ADS7128 | `hw_layer/drivers/adc/ads7128.cpp` (455)<br>`hw_layer/drivers/adc/ads7128.h` (95) | Missing |  |
| 15 | External ADC: MCP3208 | `hw_layer/drivers/adc/mcp3208.cpp` (141)<br>`hw_layer/drivers/adc/mcp3208.h` (44) | Missing |  |
| 16 | On-chip ADC: fast (MAP, knock) and slow sampling, subscriptions, off-chip ADC | `hw_layer/adc` (1477) | Partial | cefi ADC1 scan + DMA, ADC3 knock window |
| 17 | CAN hardware + TX scheduling | `hw_layer/drivers/can` (1430) | Done | cefi bxCAN CAN1/CAN2 in periph.c |
| 18 | DAC (on-chip) / MCP4728 | `hw_layer/drivers/dac.cpp` (106)<br>`hw_layer/drivers/mcp4728.cpp` (163) | Missing |  |
| 19 | External SPI flash W25Q (MRE, premium 176 module) / SST26F (subaru_eg33) | `hw_layer/drivers/flash` (1790) | Missing |  |
| 20 | I2C (hardware and bit-banged) | `hw_layer/drivers/i2c` (808) | Missing |  |
| 21 | WS2812 LEDs | `hw_layer/drivers/led` (219) | Missing |  |
| 22 | SENT decoder (ICU based) | `hw_layer/drivers/sent` (386) | Missing |  |
| 23 | MC33816 / PT2001 (GDI) | `hw_layer/mc33816.cpp` (287) | N/A | see GDI |
| 24 | HIP9011 knock chip | `hw_layer/sensors/hip9011.cpp` (697) | Missing | see Knock |
| 25 | MAX31855/MAX31856 EGT | `hw_layer/sensors/max3185x.cpp` (577) | Missing |  |
| 26 | LPS25 baro (Proteus) | `hw_layer/sensors/lps25.cpp` (218) | Missing |  |
| 27 | Accelerometers / GPS / yaw rate | `hw_layer/sensors/accelerometer.cpp` (316)<br>`hw_layer/sensors/gps_uart.cpp` (118)<br>`hw_layer/sensors/yaw_rate_sensor.cpp` (31) | Missing |  |
| 28 | ATWINC1500 WiFi BSP | `hw_layer/atwinc1500` (188) | Missing |  |
| 29 | SD card (SPI / SDIO) + FatFS | `hw_layer/mmc_card.cpp` (1568) | Partial | see Logging |
| 30 | USB mass storage | `hw_layer/mass_storage` (17785) | Missing |  |
| 31 | Microsecond timer (scheduler time base) | `hw_layer/microsecond_timer` (262)<br>`hw_layer/ports/stm32/microsecond_timer_stm32.cpp` (93) | Done | cefi TIM2 |
| 32 | Digital input capture (EXTI) | `hw_layer/digital_input/digital_input_exti.cpp` (316)<br>`hw_layer/digital_input/digital_input_exti.h` (23) | Done | cefi EXTI for trigger, VSS, flex |
| 33 | Stepper drivers | `hw_layer/stepper.cpp` (244)<br>`hw_layer/stepper_dual_hbridge.cpp` (114) | Missing | see Idle |
| 34 | Pin repository / io pins / SPI bus management / hardware init | `hw_layer/pin_repository.cpp` (327)<br>`hw_layer/pin_repository.h` (50)<br>`hw_layer/io_pins.cpp` (165)<br>`hw_layer/io_pins.h` (63)<br>`hw_layer/spi.cpp` (192)<br>`hw_layer/spi.h` (57)<br>`hw_layer/hardware.cpp` (505)<br>`hw_layer/hardware.h` (37)<br>`hw_layer/board_overrides.h` (363) | Partial | cefi board.h + hw.c/periph.c |
| 35 | K-line | `hw_layer/kline.cpp` (225) | Missing |  |
| 36 | Debounce / ignition voltage gatekeeper | `hw_layer/debounce.cpp` (156)<br>`hw_layer/ign_voltage_gatekeeper.h` (24) | Partial |  |

## MCU platforms (hw_layer/ports)

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | STM32 common (ADC v2 + ADC3, CAN, I2C, ICU, PWM, SPI, serial, flash, backup RAM, option bytes, reset cause, HSE detector, startup) | `hw_layer/ports/stm32/stm32_adc.cpp` (156)<br>`hw_layer/ports/stm32/stm32_adc_v2.cpp` (615)<br>`hw_layer/ports/stm32/stm32_adc_v2_adc3.cpp` (129)<br>`hw_layer/ports/stm32/stm32_can.cpp` (446)<br>`hw_layer/ports/stm32/stm32_i2c.cpp` (167)<br>`hw_layer/ports/stm32/stm32_icu.cpp` (301)<br>`hw_layer/ports/stm32/stm32_pwm.cpp` (251)<br>`hw_layer/ports/stm32/stm32_spi.cpp` (419)<br>`hw_layer/ports/stm32/stm32_serial.cpp` (28)<br>`hw_layer/ports/stm32/flash_int.cpp` (561)<br>`hw_layer/ports/stm32/backup_ram.cpp` (71)<br>`hw_layer/ports/stm32/stm32_opt.cpp` (133)<br>`hw_layer/ports/stm32/stm32_reset_cause.cpp` (105)<br>`hw_layer/ports/stm32/osc_detector.cpp` (187)<br>`hw_layer/ports/stm32/stm32_common.cpp` (344)<br>`hw_layer/ports/stm32/stm32_pins.cpp` (201)<br>`hw_layer/ports/stm32/rusEfiStartup.S` (38)<br>`hw_layer/ports/stm32/mcuconf_common_f4_f7.h` (450) | Partial | cefi src/plat/stm32f4 (bare metal): ADC1/ADC3, bxCAN, SPI SD, USART, flash, HSE measurement, IWDG; no I2C, ICU, HW PWM, backup RAM, option bytes |
| 2 | STM32F4 (F405/F407/F427/F429/F469 boards) | `hw_layer/ports/stm32/stm32f4` (4915) | Done | cefi F405/F407 (1 MB / 128 KB budget); Proteus F4 runs on the F429 in rusEFI |
| 3 | STM32F7 (F746/F765/F767: Proteus F7, MRE F7, alphax 4K-GDI/gold, super-uaEFI, uaEFI, Hellen 154 F7, subaru_eg33) | `hw_layer/ports/stm32/stm32f7` (4655) | Missing | ROADMAP M3 |
| 4 | STM32H7 (H743/H723: uaEFI H7 build, atlas) | `rusefi.mk` (96)<br>`config/boards/atlas/board.mk` (20)<br>`config/boards/hellen/uaefi/board.mk` (84) | Missing | rusefi.mk sets CPU_HWLAYER = ports/stm32/stm32h7, but that directory is not in this checkout (only config/stm32h7ems/efifeatures.h and an H743 SVD); atlas meta-info is disabled |
| 5 | Artery AT32F435 (at_start_f435, m74_9) | `hw_layer/ports/at32` (1620) | Missing | reuses the STM32F4 port per rusefi.mk |
| 6 | Cypress FM4 S6E2 (alpha per its readme) | `hw_layer/ports/cypress` (2699)<br>`config/boards/cypress` (3624) | N/A | meta-info disabled |
| 7 | NXP Kinetis KE1xF (alpha per its readme) | `hw_layer/ports/kinetis` (959)<br>`config/boards/kinetis` (2119) | N/A | meta-info disabled |
| 8 | Common ARM: watchdog, MPU utilities, ChibiOS/HAL config | `hw_layer/ports/arm_common.cpp` (34)<br>`hw_layer/ports/mpu_util.h` (149)<br>`hw_layer/ports/mpu_watchdog.h` (32)<br>`hw_layer/ports/reset_cause.h` (16)<br>`hw_layer/ports/chconf_common.h` (257)<br>`hw_layer/ports/rusefi_halconf.h` (217) | Partial | cefi IWDG |
| 9 | PC simulator (repo /simulator) | `../simulator` (14835) | Partial | cefi: host test suite + QEMU (mps2) instead |

## Boards (firmware/config/boards)

One row per board directory with a board.mk (48), plus directories holding only connector files or a pointer. MCU = PROJECT_CPU in the board's meta-info*.env / board.mk; Hellen boards inherit the module from hellen-common*.mk. "env disabled" = only a meta-info.*disabled* file, so CI does not build it. Hardware notes come from grep of the board sources: setupTLE9201*/etbIo/DC_Throttle (ETB), EFI_MC33816 (GDI), EFI_SOFTWARE_KNOCK, vrThreshold (VR conditioners), chip names (tle8888, tle9104, mc33810, l9779, ...).

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | `proteus` (MCU: F4 (F429), F7 (proteus_f7, proteus_f7_tcu), legacy) - 2x TLE9201 ETB (setupTLE9201IncludingStepper), SW knock, SD, LPS25 baro, 12 cylinders | `config/boards/proteus` (1821) | Partial | cefi proteus-f4 header (F4 only); VR inputs, ETB, F7 not done |
| 2 | `microrusefi` (MCU: F4 (mre_f4, mre-legacy_f4), F7 (mre_f7)) - TLE8888, 1x TLE9201 ETB, MC33816 GDI enabled, SW knock, SD, W25Q flash | `config/boards/microrusefi` (1501) | Missing | needs TLE8888 driver |
| 3 | `hellen/uaefi` (MCU: F4 / F7 (uaefi, uaefi_pro); H723 build path in board.mk) - MM100 module, ETB (DC_Throttle1), VR threshold, SW knock, SD, CAN3, MAX31855 EGT | `config/boards/hellen/uaefi` (1526) | Missing | ROADMAP M3 first target |
| 4 | `hellen/uaefi121` (MCU: F4) - MM100, 2x TLE9201 ETB, VR, SW knock, SD, MAX31855 | `config/boards/hellen/uaefi121` (1697) | Missing |  |
| 5 | `hellen/super-uaefi` (MCU: F7) - MM100, ETB (DC_Throttle1), VR, SW knock, SD, MAX31855 | `config/boards/hellen/super-uaefi` (1921) | Missing |  |
| 6 | `hellen/alphax-2chan` (MCU: F4) - MM144, VR threshold, SW knock | `config/boards/hellen/alphax-2chan` (780) | Missing |  |
| 7 | `hellen/alphax-4chan` (MCU: F4 / F7) - mega144, 1x TLE9201 ETB, VR, SW knock (mega module) | `config/boards/hellen/alphax-4chan` (1307) | Missing |  |
| 8 | `hellen/alphax-4K-GDI` (MCU: F7) - mega144, MC33816 GDI, TLE9104, 1x TLE9201 ETB, SD | `config/boards/hellen/alphax-4K-GDI` (1276) | Missing | GDI board |
| 9 | `hellen/alphax-8chan` (MCU: F4 / F7) - mega176, 2x TLE9201 ETB, VR, SD | `config/boards/hellen/alphax-8chan` (2034) | Missing |  |
| 10 | `hellen/alphax-8chan-revA` (MCU: F4/F7 (no env)) - MM144, 2x TLE9201, VR, SW knock | `config/boards/hellen/alphax-8chan-revA` (1297) | Missing | older revision |
| 11 | `hellen/alphax-gold` (MCU: F7) - mega144, TLE9104, 2x TLE9201 ETB, VR, SD | `config/boards/hellen/alphax-gold` (1448) | Missing |  |
| 12 | `hellen/alphax-silver` (MCU: F4) - MM100, TLE9104, VR | `config/boards/hellen/alphax-silver` (931) | Missing |  |
| 13 | `hellen/alphax-silver-revA` (MCU: F4) - MM100, TLE9104, VR | `config/boards/hellen/alphax-silver-revA` (761) | Missing |  |
| 14 | `hellen/hellen-honda-k` (MCU: F4) - mega144, ETB (etbIo[0]) | `config/boards/hellen/hellen-honda-k` (1205) | Missing |  |
| 15 | `hellen/hellen121nissan` (MCU: F4) - MM144, ETB, SW knock | `config/boards/hellen/hellen121nissan` (1386) | Missing |  |
| 16 | `hellen/hellen121vag` (MCU: F4) - MM176, ETB, VR, SW knock | `config/boards/hellen/hellen121vag` (1431) | Missing |  |
| 17 | `hellen/hellen128` (MCU: F4) - MM176 (Mercedes), 2 ETB (etbIo[0..1]), VR, SW knock | `config/boards/hellen/hellen128` (1488) | Missing |  |
| 18 | `hellen/hellen154hyundai` (MCU: F4 (rev A-C)) - MM144, 2 ETB io, SW knock, SD | `config/boards/hellen/hellen154hyundai` (1557) | Missing |  |
| 19 | `hellen/hellen154hyundai_f7` (MCU: F7 (rev D+)) - mega144, MC33810, 2x TLE9201 | `config/boards/hellen/hellen154hyundai_f7` (1590) | Missing |  |
| 20 | `hellen/hellen81` (MCU: F4 original module (no env)) - MM176, SW knock | `config/boards/hellen/hellen81` (1068) | Missing |  |
| 21 | `hellen/hellen88bmw` (MCU: F4 (no env)) - MM144, ETB | `config/boards/hellen/hellen88bmw` (479) | Missing |  |
| 22 | `hellen/hellen-112-17` (MCU: F4 (no env)) - MM100, ETB (DC_Throttle1), SW knock | `config/boards/hellen/hellen-112-17` (1002) | Missing |  |
| 23 | `hellen/hellen-gm-e67` (MCU: no PROJECT_CPU, no env) - MM144, 1x TLE9201, SW knock | `config/boards/hellen/hellen-gm-e67` (1623) | Missing |  |
| 24 | `hellen/hellenMiataNA6` (MCU: F4) - MM176, SW knock | `config/boards/hellen/hellenMiataNA6` (900) | Missing | same cars as cefi presets |
| 25 | `hellen/hellenMiataNA96` (MCU: F4) - MM144, ETB io, SW knock | `config/boards/hellen/hellenMiataNA96` (856) | Missing | same cars as cefi presets |
| 26 | `hellen/hellenMiataNB1` (MCU: F4) - MM144, SW knock | `config/boards/hellen/hellenMiataNB1` (924) | Missing | same cars as cefi presets |
| 27 | `hellen/hellenMiataNB2` (MCU: F4) - MM176, ETB io, SW knock | `config/boards/hellen/hellenMiataNB2` (1260) | Missing | same cars as cefi presets |
| 28 | `hellen/small-can-board` (MCU: F4 (+ debug env)) - MM64 module, EFI_ELECTRONIC_THROTTLE_BODY=FALSE (CAN I/O board) | `config/boards/hellen/small-can-board` (434) | N/A | not an engine ECU |
| 29 | `frankenso_na6` (MCU: F4) - Frankenso (F407 Discovery based) | `config/boards/frankenso_na6` (405) | Missing |  |
| 30 | `subaru_eg33` (MCU: F7 (with / without bootloader)) - MC33810, TLE6240, MC33972, SST26 flash, SD | `config/boards/subaru_eg33` (2697) | Missing |  |
| 31 | `f407-discovery` (MCU: F4 (F407)) - dev board; MC33810 / TLE9104 test configs, SW knock | `config/boards/f407-discovery` (296) | Missing | cefi uses a Discovery only as the trigger stimulator |
| 32 | `f429-discovery` (MCU: F4 (F429)) - dev board | `config/boards/f429-discovery` (2008) | Missing |  |
| 33 | `nucleo_f429` (MCU: F4 (F429)) - dev board, Ethernet | `config/boards/nucleo_f429` (103) | Missing |  |
| 34 | `nucleo_f767` (MCU: F7 (3 envs incl. debug, osc)) - dev board, Ethernet | `config/boards/nucleo_f767` (97) | Missing |  |
| 35 | `nucleo_f413` (MCU: F4 (env disabled)) - dev board | `config/boards/nucleo_f413` (11) | N/A |  |
| 36 | `f429-208` (MCU: F4 (env disabled)) | `config/boards/f429-208` (1892) | N/A |  |
| 37 | `f469-discovery` (MCU: F4 (env disabled)) - EFI_ELECTRONIC_THROTTLE_BODY=FALSE | `config/boards/f469-discovery` (50) | N/A |  |
| 38 | `f746-discovery` (MCU: F7 (F745/F746, env disabled)) - SD, Ethernet | `config/boards/f746-discovery` (183) | N/A |  |
| 39 | `prometheus/f405` (MCU: F4 (no env)) - Prometheus board | `config/boards/prometheus/f405` (6) | N/A |  |
| 40 | `prometheus/f469` (MCU: F4 (no env)) - Prometheus board | `config/boards/prometheus/f469` (6) | N/A |  |
| 41 | `at_start_f435` (MCU: AT32F435 (env disabled)) - dev board | `config/boards/at_start_f435` (93) | N/A |  |
| 42 | `m74_9` (MCU: AT32F435 (env disabled)) - OEM Itelma M74.9 with L9779, ETB | `config/boards/m74_9` (2415) | Missing |  |
| 43 | `s105` (MCU: F4 (F407, env disabled)) - OEM UAZ S105 ECU | `config/boards/s105` (1448) | N/A |  |
| 44 | `tdg-pdm8` (MCU: F4 (env disabled)) - power distribution module | `config/boards/tdg-pdm8` (323) | N/A | not an engine ECU |
| 45 | `atlas` (MCU: H7 (H743, env disabled)) - SW knock | `config/boards/atlas` (68) | N/A |  |
| 46 | `cypress` (MCU: Cypress FM4 (env disabled)) - alpha port | `config/boards/cypress` (3624) | N/A |  |
| 47 | `kinetis` (MCU: Kinetis MKE16F (env disabled)) - alpha port | `config/boards/kinetis` (2119) | N/A |  |
| 48 | `test-build-guards` (MCU: F4) - CI build-guard test target | `config/boards/test-build-guards` (40) | N/A |  |
| 49 | `hellen/hellen-coyote` (MCU: connectors only) | `config/boards/hellen/hellen-coyote` (1003) | N/A | no board.mk |
| 50 | `hellen/hellen-honda-obd2a` (MCU: connectors only) | `config/boards/hellen/hellen-honda-obd2a` (16) | N/A | no board.mk |
| 51 | `hellen/hellen-hyundai-pb-mt` (MCU: connectors + readme ("GDI 154 pin")) | `config/boards/hellen/hellen-hyundai-pb-mt` (901) | N/A | no board.mk |
| 52 | `hellen/nissan64` (MCU: connectors only) | `config/boards/hellen/nissan64` (16) | N/A | no board.mk |
| 53 | `hellen/uabrain` (MCU: readme: moved to github.com/rusefi/fw-uaBrain) | `config/boards/hellen/uabrain` (1) | N/A | out of tree |
| 54 | `core8` (MCU: readme: moved to github.com/rusefi/fw-custom-core8) | `config/boards/core8` (0) | N/A | out of tree |
| 55 | `lambda-x2` (MCU: connectors + readme) - wideband controller hardware | `config/boards/lambda-x2` (230) | N/A | not an ECU |
| 56 | `Benelli_Walbro` (MCU: connectors only) | `config/boards/Benelli_Walbro` (475) | N/A | no board.mk |
| 57 | Hellen MCU modules and shared code (MM64/100/144/176, mega 144/176, board ID, LEDs, knock config) | `config/boards/hellen/hellen_common.cpp` (363)<br>`config/boards/hellen/hellen_board_id.cpp` (388)<br>`config/boards/hellen/hellen_board_id.h` (77)<br>`config/boards/hellen/hellen_board_id_resistors.h` (14)<br>`config/boards/hellen/hellen_knock_config.h` (28)<br>`config/boards/hellen/hellen_leds_64.cpp` (16)<br>`config/boards/hellen/hellen_leds_100.cpp` (13)<br>`config/boards/hellen/hellen_leds_144.cpp` (14)<br>`config/boards/hellen/hellen_leds_176.cpp` (13)<br>`config/boards/hellen/pca_board_id.h` (75)<br>`config/boards/hellen_meta.h` (226)<br>`config/boards/hellen_mm64_meta.h` (89)<br>`config/boards/hellen_mm100_meta.h` (135)<br>`config/boards/hellen_mm176_meta.h` (182)<br>`config/boards/hellen_original_mcu_meta.h` (24)<br>`config/boards/hellen_premium176_meta.h` (180)<br>`config/boards/hellen_all_meta.h` (6)<br>`config/boards/hellen_logic.h` (133)<br>`config/boards/hellen/hellen-common.mk` (34)<br>`config/boards/hellen/hellen-common64.mk` (16)<br>`config/boards/hellen/hellen-common100.mk` (12)<br>`config/boards/hellen/hellen-common144.mk` (15)<br>`config/boards/hellen/hellen-common176.mk` (10)<br>`config/boards/hellen/hellen-common-mega144.mk` (6)<br>`config/boards/hellen/hellen-common-mega176.mk` (8) | Missing | ROADMAP M3 "MCU module" level |
| 58 | Board ID, proteus/MRE meta headers | `config/boards/board_id.cpp` (101)<br>`config/boards/board_id.h` (13)<br>`config/boards/proteus_meta.h` (146)<br>`config/boards/mre_meta.h` (76) | Partial | cefi proteus-f4 header cites proteus_meta.h |

## Anything else significant

| # | Feature | rusEFI source (lines) | cefi | Note |
|---|---|---|---|---|
| 1 | Main loop (1 kHz MainLoop with 500/250/200/20 Hz flags) and periodic fast (200 Hz) / slow (20 Hz) controllers | `controllers/core/main_loop.cpp` (75)<br>`controllers/core/main_loop.h` (51)<br>`controllers/core/main_loop_controller.h` (40)<br>`controllers/engine_controller.cpp` (903)<br>`controllers/system/periodic_task.cpp` (21)<br>`controllers/system/periodic_task.h` (47)<br>`controllers/system/periodic_thread_controller.h` (102)<br>`controllers/system/thread_controller.h` (101) | Done | cefi 1 kHz main loop; rusEFI MainLoop slow/fast hooks still "TODO", the work runs in PeriodicTimerController (ChibiOS virtual timers) |
| 2 | Engine object, engine modules registry, engine state | `controllers/algo/engine.cpp` (693)<br>`controllers/algo/engine.h` (447)<br>`controllers/algo/engine2.cpp` (239)<br>`controllers/algo/engine_state.h` (95)<br>`controllers/algo/engine_state.txt` (90)<br>`controllers/core/engine_module.h` (72)<br>`controllers/modules/modules.mk` (36)<br>`controllers/modules/generated` (56) | Partial | cefi ce_engine struct |
| 3 | Tune storage: internal flash, MFS (ChibiOS managed flash), SD-backed, persistent store, burn rules | `controllers/storage.cpp` (578)<br>`controllers/storage.h` (131)<br>`controllers/storage_flash.cpp` (186)<br>`controllers/storage_mfs.cpp` (153)<br>`controllers/storage_sd.cpp` (176)<br>`controllers/storage_weaks.cpp` (23)<br>`controllers/flash_main.cpp` (318)<br>`controllers/flash_main.h` (42)<br>`controllers/persistent_store.cpp` (49)<br>`hw_layer/flash_int.h` (181) | Partial | cefi two sectors (10, 11) with CRC scan and sequence words, compaction flash to flash (hw.c, ce_store.c); burn refused while busy |
| 4 | Engine configuration API and validation (engine_configuration.cpp, basic_configuration, firing/engine math) | `controllers/algo/engine_configuration.cpp` (858)<br>`controllers/algo/engine_configuration.h` (111)<br>`controllers/algo/basic_configuration.cpp` (166)<br>`controllers/math/engine_math.cpp` (161)<br>`controllers/math/engine_math.h` (131) | Done | ce_cfg_check |
| 5 | Math utilities in tree: PID, interpolation, biquad, deadband, exp average, CRC8 Honda K, TinyMT random | `util/math` (1090)<br>`util/tinymt32.c` (145)<br>`util/tinymt32.h` (257)<br>`util/efilib.cpp` (272)<br>`util/efilib.h` (196) | Partial | cefi ce_math.c/ce_ctl.c integer PID + interpolation; floating point now allowed |
| 6 | Hysteresis helpers, max-limit-with-hysteresis, state sequence, big buffer | `controllers/hysteresis.cpp` (14)<br>`controllers/hysteresis.h` (34)<br>`controllers/max_limit_with_hysteresis.h` (25)<br>`controllers/core/state_sequence.cpp` (49)<br>`controllers/core/state_sequence.h` (114)<br>`controllers/core/big_buffer.cpp` (70)<br>`controllers/core/big_buffer.h` (52) | Partial |  |
| 7 | Generated code checked into the tree: per-board config structs and constants (41 engine_configuration_generated_structures_<board>.h copies, about 10000 lines each; one counted here), enum-to-string, page headers | `controllers/generated/engine_configuration_generated_structures_uaefi.h` (10098)<br>`controllers/generated/page_1_generated.h` (16)<br>`controllers/generated/enums` (64)<br>`controllers/algo/auto_generated_enginetypes.cpp` (611)<br>`controllers/algo/auto_generated_commonenum.cpp` (1289)<br>`controllers/sensors/auto_generated_sensor.cpp` (204) | N/A | cefi has one generator (tools/mkini.c) |
| 8 | Submodules not in the checkout compared: ChibiOS, ChibiOS-Contrib, libfirmware (PID, PT2001, efitime, ...), ext/lua, luaaa, ext/openblt, wideband_firmware, uzlib, magic_enum | `../.gitmodules` (61) | N/A | line counts above exclude them; libfirmware holds code the firmware links (e.g. PT2001 per common_libfirmware.mk) |

## Tune pages and the page table (step 4d)

Where cefi's TunerStudio pages and stored tune differ from rusEFI's (4185dc5), and why. The page
identifiers, `page4_s` and `blend_table_s` are rusEFI's byte for byte.

| id | cefi | rusEFI | why |
|---|---|---|---|
| D1 | settings are two pages: 0x0000 (page 1, 4096 bytes) and 0x0500 (page 2, 26624 bytes) | one `persistent_config_s` page, 0x0000 | cefi's first page layout is frozen (stored tunes, `msq2cefi`); everything new goes on page 2 |
| D3 | page-2 offsets are cefi's area layout (`ce_p2_<area>.h`), not `persistent_config_s` offsets | the config struct's offsets | areas let ports add fields without touching each other's lines; the names, types, scales and limits are rusEFI's and `.msq` constants match by name |
| D4 | revision stamps (`tune1_rev`, `tune2_rev`, `tune4_rev`) and per-field revisions | none: a field added to `persistent_config_s` moves the layout and the stored tune is refused | stored tunes survive the merges of the ports (a new field takes its default, not 0) |
| D5 | the F405's Lua page is 8192 bytes | 8000 default, boards up to 48000 | RAM (the F7, H7 and AT32 keep their per-board size) |
| D6 | the page-4 flash record is 4 bytes longer than the TunerStudio page (`tune4_layout`, `tune4_rev`) | `ExtraPageContainer` header (version, CRC) | the analogue; TunerStudio sees 1268 bytes |
| D7 | `torqueRpmBins` and `torqueLoadBins` keep `setRpmTableBin` / 0..100 after a reset | zero: `resetConfigurationExt` runs `setDefaultBaseEngine` before `resetExtraPages`, whose `ZERO_STRUCT` clears them | an all-zero axis makes the torque table degenerate |
| D8 | settings-2 bit positions are cefi's (every BIT at its byte, bit 0), a restart bit must own its byte | rusEFI packs its bit members into 32-bit words | the byte-granular hold (`ce_tune.h`); the RAM is one bit each either way |
| D9 | `secondVeTableInput`, `secondIgnitionTableInput` are 0..511 numbers (U16 scalars) | `bits, U16, [0:8]` with the brain pin name list | cefi has no pin name table for switch inputs; same offset and type |
| D10 | the `gppwm_channel_e` list names "Gear", not "Gear (detected)" | the long name | C89 caps a string constant at 509 characters |
| D11 | the second-table and torque load bins are `0..650`, units "kPa" | limit and scale are `bitStringValue` expressions | the expressions are `.ini` display only; the bytes are the same |

## 1. Totals per area

rusEFI lines = unique files cited in the area (a file shared by several rows counts once). Large data or vendored files inflate some areas: Logging includes ext/FatFS (about 22.8k lines, 15.6k of them ffunicode.c tables) and the 16.5k-line USB ramdisk image; Hardware drivers also includes that ramdisk image; Lua includes 13.7k lines of generated value lookup; Boards includes the generated connector and pin files. Vendored ChibiOS copies under config/boards/cypress and config/boards/kinetis (OS/os/) and ext/cmsis-svd are excluded.

| Area | Rows | Done | Partial | Missing | N/A | rusEFI lines |
|---|---|---|---|---|---|---|
| Triggers (trigger_type_e, every TT_ value) | 105 | 95 | 3 | 0 | 7 | 3880 |
| Trigger infrastructure (decoding engine, VVT inputs, emulation) | 14 | 5 | 4 | 5 | 0 | 11423 |
| Engine presets (engine_type_e, firmware/config/engines) | 109 | 0 | 8 | 59 | 42 | 8667 |
| Fuel | 35 | 13 | 15 | 6 | 1 | 7942 |
| Ignition | 22 | 6 | 9 | 7 | 0 | 6080 |
| Idle | 9 | 3 | 1 | 4 | 1 | 3089 |
| VVT / VVL | 5 | 0 | 2 | 3 | 0 | 2126 |
| Boost | 5 | 1 | 1 | 3 | 0 | 2162 |
| Electronic throttle (ETB) | 10 | 0 | 1 | 9 | 0 | 3548 |
| GDI | 4 | 0 | 0 | 0 | 4 | 1487 |
| Launch, traction, limits and protections | 18 | 4 | 8 | 5 | 1 | 3652 |
| Sensors (each type / driver) | 37 | 13 | 10 | 13 | 1 | 9357 |
| Actuators and outputs | 18 | 5 | 9 | 4 | 0 | 9365 |
| Knock | 6 | 0 | 2 | 4 | 0 | 4941 |
| CAN (controllers/can) | 23 | 1 | 4 | 17 | 1 | 9012 |
| Serial, TunerStudio, console, binary protocol | 20 | 3 | 2 | 14 | 1 | 14066 |
| Logging (SD, MLG, tooth logger, composite) | 14 | 1 | 8 | 4 | 1 | 53733 |
| Lua (runtime and the bindings surface) | 15 | 4 | 10 | 1 | 0 | 22247 |
| Bootloader, OpenBLT, updates | 8 | 1 | 1 | 5 | 1 | 6102 |
| Hardware drivers (hw_layer/drivers and hw_layer) | 36 | 3 | 4 | 28 | 1 | 41437 |
| MCU platforms (hw_layer/ports) | 9 | 1 | 3 | 3 | 2 | 40933 |
| Boards (firmware/config/boards) | 58 | 0 | 2 | 34 | 22 | 58442 |
| Anything else significant | 8 | 2 | 4 | 0 | 2 | 20993 |
| **All areas** | 588 | 161 | 111 | 232 | 88 | 291584 (unique files overall) |

## 2. Suggested porting order (with rough size)

The order puts first what most rusEFI users need to switch, and what is mostly data. "rusEFI lines" are from the tables above. "cefi size" is a rough guess of new C in cefi. Translating line by line usually shrinks the code: no C++ templates, no ChibiOS glue, one tune page.

| Step | What | rusEFI lines involved | cefi size (rough) | Why here |
|---|---|---|---|---|
| 1 | **Trigger shapes as data.** Extend `ce_shape` (ce_trigtab.h) to hold both edges, sync-gap from/to ranges, and the 2-stroke and N-times-crank modes. Write a host tool that turns `config/triggers.yaml` (97 shapes) into ce_trigtab tables. Hand-add the 7 shapes the yaml lacks (LT1 Optispark, Suzuki 36-2-2, VK56DE crank and cam, BMW VANOS reluctor, Viper V10 crank) from their decoder files. Map all of them in msq2cefi `map_trigger()`. | decoders ~2900 (shape code) + triggers.yaml 2085 | 800-1200 C + generated tables | Every user needs their trigger. It is pure data with a generic decoder. Covers 82 Missing rows and 7 Partial rows. |
| 2 | **VVT cam decoders.** Add `vvt_mode_e` (37 modes) through getVvtTriggerType, decode up to 4 cam inputs, and run one PID per cam. | trigger_central.cpp 1456 (part), vvt.cpp 282 | 600-900 | Reuses step 1's shapes. Needed by NB2, NC, Honda K, Coyote, BMW and VQ users. |
| 3 | **Sensor presets and curves.** Add the 16 MAP sensor types, the analog wideband types (ego.cpp), the thermistor presets, a second analog lambda, and oil/fuel-pressure, oil-temperature, aux-temperature and fuel-level inputs. Make msq2cefi map them. | init/sensor 1855, sensors/impl ~1500 | 400-700 | Mostly data. Every imported tune names a sensor type. |
| 4 | **Fuel and ignition gaps.** In order: dwell vs rpm, IAT fuel correction, cranking cycle/TPS multipliers, injection start/centre timing, idle VE and idle-advance tables, per-cylinder trim tables, 2-D CLT/IAT timing correction, multispark, LTFT (and LTIT), wall wetting, tCharge model, small-pulse injector model, sensed fuel-pressure compensation, second tables and blends. | fuel ~3500, ignition ~1300, LTFT 375 | 1500-2200 | These rusEFI tune fields have no cefi home today, so msq2cefi drops them. |
| 5 | **Tooth logger, composite logger and the missing TS commands** ('A', 'V', 'e', '9', 'G'/'E', 'L', 'l', '8', page reads). | tooth_logger 880, tunerstudio.cpp 1368 (part) | 400-600 | Needed to set up any new trigger from step 1. This is ROADMAP M1. |
| 6 | **Protections and limits.** Add limp reasons, oil-pressure protection, injector duty cut, the lambda-protection table, the full DFCO, a reworked launch (fuel cut, ramps), rolling launch and the shift torque reduction tables. | limp_manager 437, launch/shift/rolling ~580, lambda_monitor 127, dfco 149 | 600-900 | Safety. Small and self-contained. |
| 7 | **STM32F7 port and the Hellen MCU-module layer** (MM100/144/176 and mega modules, board ID). First boards: uaEFI and Proteus F4 completion, with VR-threshold PWM, a second CAN bus, I2C and SDIO. | ports/stm32f7 4616 (mostly vendor HAL flash), hellen common ~1500, board dirs 200-1000 each | 1500-2500 | Without this, most rusEFI hardware owners cannot run cefi. This is ROADMAP M3. |
| 8 | **Engine presets for the boards from step 7** (NA/NB/NC Hellen presets, uaEFI and Proteus presets). Port each preset with its board. | config/engines 6414 total | 30-150 each | Data, but tied to board pins. msq2cefi already covers users who bring a tune. |
| 9 | **Electronic throttle.** Port the DC-motor layer, the TLE9201 driver, ETB PID with bias, pedal map, autotune and autocal, redundant TPS/pedal, jam detection, and ETB idle. Then the electronic wastegate. | electronic_throttle 1557, dc_motors 272, tle9201 320, redundant sensors ~200, init_tps 405 | 1500-2000 | Required by every Hellen/uaEFI/Proteus drive-by-wire car. Needs careful safety tests. |
| 10 | **Outputs and actuators.** Stepper idle (step/dir and dual H-bridge), 4 GPPWM channels with all axes, PWM fans, fuel pump PWM with pressure loop, alternator table, two-wire idle solenoid, tach options, speedometer, and DAC. | ~1800 | 800-1200 | Common on older cars and race builds. |
| 11 | **CAN integrations as data.** Add the 13 dash protocols, CAN VSS, AEM X-series lambda and EGT, IMUs, a multi-bus core with baud selection, the full OBD-II PID set, CAN sensors, and the MS IO box. Then ISO-TP/UDS and TS over CAN. | controllers/can 6829 | 1500-2500 (part tables) | Many users choose rusEFI for CAN dash support. This is ROADMAP M6. |
| 12 | **Knock and other diagnostics.** Two knock banks with cylinder maps, a gain table, a max-retard table and knock fuel trim, plus burst knock, misfire detection, the DTC manager with blink codes, and SD tooth logs and DTC logs. | knock ~600, misfire 287, dtc ~800 | 800-1200 | Engine-saving features. |
| 13 | **Smart-chip boards.** TLE8888 (microRusEFI), TLE9104 (alphax), MC33810, L9779 and TLE6240, each as a non-blocking SPI state machine. | gpio drivers ~6700 | 1500-2500 | Only owners of those boards need these. The watchdog timing is RTOS-sensitive (see section 3). |
| 14 | **Niche features.** Antilag, traction control (wheel speeds), nitrous extras, VVL, trailing spark, odd-fire offsets, stage-2 injectors, HPFP and GDI (MC33816/PT2001, whose code is in libfirmware and not in the checkout compared), TCU, rotational idle, K-line, BEAN and GPS. | ~4000 plus libfirmware | 2000-4000 | Small user groups, or the work needs hardware that cefi boards don't have yet. |
| 15 | **Updates and connectivity.** OpenBLT compatibility (only if needed alongside DFU), USB mass storage, WiFi, Ethernet and Bluetooth. | bootloader 1657, hw_layer/openblt ~2600, mass_storage 18k (16.5k of it is the ramdisk image) | 1000+ | Convenience. Several of these depend on RTOS-style blocking stacks. |
| 16 | **Lua**, or the data-defined CAN rules from ROADMAP M6 instead. | controllers/lua 4373 (+ 13.7k generated lookup) + the Lua 5.4 interpreter (submodule, not in clone) | 3000+ plus the interpreter | Largest and least deterministic item. See section 3. |

## 3. What is structurally hard without an RTOS (from the rusEFI code)

cefi runs one 1 kHz main loop plus prioritized interrupts. rusEFI's own timing (1 kHz MainLoop, `controllers/core/main_loop.h`; 500 Hz ETB, 200 Hz fast and 20 Hz slow callbacks through `PeriodicTimerController`, `controllers/engine_controller.cpp:117,127`) maps onto that loop directly. The `main_loop.cpp:57-66` TODOs show rusEFI itself is moving that way. The parts below depend on blocking, preemption or timeouts.

1. **Lua scripts.** `controllers/thread_priority.h:58-59` says the Lua interpreter "must be lowest priority, as the user's code may get stuck in an infinite loop". The script runs in its own thread (`lua.cpp:263`) and sleeps between ticks (`lua.cpp:305-321`). With no preemption, a slow or looping script, or a garbage-collector pause, stops the 1 kHz loop (idle, ETB, boost, logging). The only no-RTOS fix is a budget: a `lua_sethook` instruction-count limit and incremental GC steps per loop pass. Even then a single C binding call or allocation cannot be interrupted.
2. **Smart power-chip drivers with watchdogs** (TLE8888, L9779, MC33810, TLE9104, TLE6240, MC33972, DRV8860, PCA9685, TLE9201, ADS7128, HIP9011, MC33816). Each runs a thread that blocks in `chSemWaitTimeout` and does synchronous SPI (`tle8888.cpp:822`). The TLE8888 also needs its function watchdog fed every 20 ms (`FWD_PERIOD_MS`, `tle8888.cpp:129`) and its window watchdog served at 100.8 + 6.4 ms inside a 12.8 ms window (`:133`, `:764-771`). Without threads, each must become a DMA-driven SPI state machine stepped from the loop or an interrupt. Any long main-loop stall (see item 3) misses the window and resets the chip outputs.
3. **Flash writes stall the CPU.** `controllers/storage.cpp:44-62` says writing internal flash "can cause cpu freeze" and postpones tune and LTFT writes until the engine is stopped, unless the MCU can flash while running. `storage_mfs.cpp` adds garbage collection. Not an RTOS feature, but rusEFI hides it in a low-priority storage thread (`PRIO_STORAGE_MANAGER`). cefi must keep refusing burns while running, as it does today (`ce_ts.c:117`, CE_TS_BUSY), and periodic LTFT saves need the same rule.
4. **SD card, FatFS and USB mass storage.** `mmc_card.cpp` runs in its own thread (`PRIO_MMC`) with blocking SPI or SDIO. Its comment at `mmc_card.cpp:173-176` warns the TS thread can preempt mid-transaction. The USB mass-storage thread (`mass_storage_device.cpp:201-223`) serves host block reads by blocking on the card. cefi already has a non-blocking append-only FAT writer. Full FatFS (reading, listing, deleting files) and USB MSD need a split-phase block device, because FatFS's API is synchronous.
5. **Multi-frame transport waits.** ISO-TP sleeps between consecutive frames (`isotp.cpp:320,675` `chThdSleepMicroseconds(separationTimeUs)`). The wideband CAN firmware update waits for an ACK event (`rusefi_wideband.cpp:79` `chEvtWaitAnyTimeout`) and sleeps 200 ms (`:281`). Both must become timed state machines. This is not hard, but each one has to be rewritten, not translated.
6. **Network stacks.** The Ethernet console starts lwIP's `tcpip_thread` and a driver thread (`modules/ethernet_console/ethernet_console.cpp:5-30`). The ATWINC1500 WiFi driver and its firmware updater also assume blocking sockets. lwIP has a NO_SYS mode, but the socket API used here does not work in it.
7. **Software knock processing** runs in `KnockThread` at `PRIO_KNOCK_PROCESS` (`software_knock.cpp:114-116`), so a long filter pass over each cylinder's sample block never delays engine work. cefi already runs a Goertzel filter. Porting rusEFI's biquad/FFT spectrogram at 12 cylinders and high rpm must be split across loop passes or moved to a low-priority interrupt to stay under 1 ms.
8. **Minor items that simply need a state machine.** The SENT decoder (an ISR posts to a mailbox and a thread decodes it, `sent.cpp:79,88`). The stepper (a thread sleeps per step, `stepper.cpp:202`). The bench test (`bench_test.cpp:150` sleeps between pulses, with a semaphore at `:183`). The CAN TX mutex (`can_msg_tx.cpp:72-91`) and CAN RX thread (`can_hw.cpp:59`). The DTC manager, K-line, GPS and MAX3185x threads, which block on UART or SPI. The per-channel TunerStudio threads. None of these is hard, but none can be translated line by line.


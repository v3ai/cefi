# Stress test (0.3)

Five independent reviewers each built their own harness outside the tree, against the
core and the firmware, and ran it under ASan and UBSan. Every finding below was
reproduced before it was fixed. Each fix comes with a test in the host suite.

## What was run

- **Tune fuzzing:** about 17,000 mutated tunes through the tune check. Each accepted
  tune ran through the engine on every trigger, with 1–12 cylinders, random firing
  orders and every ignition and injection mode. Inputs covered extreme ADC values, rpm
  jumps from 1 to 20,000, and dropped and noise edges. A further 3,000 fully random pages
  were fed through the decoder.
- **Trigger torture:**
  - NA, NB, 36-1, 60-2, 12-1, cam wheels and a V12 at 9000 rpm.
  - Edge jitter, single glitches and random noise pulses.
  - Cam dropouts, rpm steps of ×0.2 to ×5 in one turn, slow uneven cranking, the 32-bit
    clock wrap, and 320 stalls.
  - Invariants checked: coil on-time, stuck outputs, outputs without sync, queue
    overflow, recovery and spark angle.
- **Protocol fuzzing:** TunerStudio frames, CAN, FAT32 images (looping and out-of-range
  cluster chains, a full disk), and the wideband bootloader client against a
  misbehaving bootloader.
- **Firmware review:** interrupt races, the real-time budget, registers against RM0090,
  and safe states on reset, fault and tune change.

## Found and fixed

| Finding | Effect before | Now |
|---|---|---|
| Missing-tooth decoder: one glitch half a tooth wide, or a sudden 40 % slow-down, shrank the learned tooth gap. Every later tooth then read as the missing-tooth gap. | Sync lost for good while the engine kept turning: no spark, no fuel. | A tooth after a gap always counts as ordinary, so the decoder recovers at the next gap. A gap out of place drops sync instead of re-syncing on it. |
| Wheel and NB cam: one noise pulse on the cam input moved the phase by 360°. | Coil-on-plug and sequential outputs ran a turn out, with sync still reported. | Cam edges more than 90° from the cam position are ignored. Full sync needs two agreeing cam teeth. Once confirmed, the phase moves only after two disagreeing teeth about a cycle apart. |
| Per-cylinder fuel trim applied after the 90 % duty cap. | At full load with a +20 % trim, the pulse outlasted its period and wrapped to about 650 µs: that cylinder ran very lean. | The trimmed pulse is capped. A trim of −100 % or below gives no fuel instead of a wrapped pulse. |
| The tune check did not range-check values. | A fuel trim of −110 % gave a 1.6 s injector pulse; corrupt tables gave 18 s pulses, idle duty past 100 % and advance of thousands of degrees. | Every scalar and every table cell must be within its TunerStudio limits. |
| FAT32: a root-directory chain that loops or points past the volume. | Starting the log never returned (a hang at boot with that card). | Refused as "no file system". |
| Burn with a bench or priming pulse still queued. | The pulse could not end during the 1–2 s erase. | The burn waits for the output queue to empty. |
| Trigger or output settings edited with the engine running. | Restarted the engine core: every coil cut mid-dwell, sync lost. | The change waits until the engine stops; the rest of the edit applies at once. |

## Open

- **Interrupt cost** (mostly fixed). With 12 cylinders on coil-on-plug and sequential fuel
  and a 60-2 wheel at 8000 rpm, one tooth cost about 5,400 instructions (`./build.sh
  bench`: tools/bench.c on the Cortex-M4 in QEMU, SysTick under `-icount shift=0`,
  calibrated on a block of nops; 5,840 at `-Os`). The scheduler converted angles to
  times with a 64-bit division each, about 40 of them per tooth. Now it computes two
  factors once per tooth (microseconds per centidegree and the inverse, one 32-bit
  division each) and every conversion is a multiply and a shift; the sums of angles
  are wrapped once instead of three times, the dwell and pulse angles are converted
  once and shared by the cylinders without trim, and the per-tooth speed in the
  decoder uses a 32-bit division. Result: about 1,940 instructions per tooth (2,040 at
  `-Os`), roughly 12 µs at 168 MHz, a quarter of the tooth period at 8000 rpm instead
  of a third. The factors' rounding adds at most 0.04 µs to a conversion across a whole
  cycle and 6e-5 relative to an angle at 200 rpm (the comment above `tscale` in
  ce_engine.c has the bounds); every spark still lands within ±0.15° and every pulse
  within ±1 µs in the tests. What is left is about 600 instructions in the decoder and
  about 50 per cylinder per tooth in the loops. The roadmap's "under 1,000" would need
  the loops to skip cylinders whose event cannot fall in this tooth (a list sorted by
  angle), which is not done. The trigger and timer interrupts still share a priority,
  so a tooth still delays an output by up to its run time. Measured in QEMU
  instruction counts, not on silicon.
- **SD logging** (fixed). The card is no longer waited for. The card start-up and each
  sector transfer are state machines in periph.c that get about 100 µs of SPI work per
  1 ms tick (`hw_sd_tick`) and keep their place when the budget ends; the wait for a
  card that is busy writing polls one byte per tick. The core block interface became
  asynchronous in a simple way: a callback may answer `CE_FAT_BUSY`, and the caller
  repeats the same call; `ce_fat_*` and the logger (`ce_log_start/poll/stop`) are
  resumable the same way, so with a card that is never busy they behave as before. The
  tests run the same file operations and the logger on a RAM disk that answers busy 0–3
  times per transfer and check that the card ends up bit for bit as with a fast one.
  The one place that still waits is a reboot or DFU command: up to 1.5 s for the log to
  close, with the watchdog fed. Not run against a real card (QEMU has none).
- **Heavy trigger noise** (about one stray pulse per crank turn) still costs sync on the
  wheel decoder and timing on NA. Real boards filter in hardware; input capture with a
  timer would make the timestamps independent of interrupt latency.
- **A FAT32 boot sector claiming more sectors than the card has** is believed; the card
  then refuses the writes past its end.

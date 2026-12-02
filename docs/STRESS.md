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

- **Interrupt cost.** With 12 cylinders on coil-on-plug and sequential fuel and a 60-2
  wheel, one tooth costs about 5,600 instructions, roughly 35–50 µs at 168 MHz. That is
  30–40 % of the 125 µs tooth period at 8000 rpm. It also adds up to about 2° of output
  jitter, because the trigger and timer interrupts share a priority. Measured in QEMU,
  not on silicon. Precomputing the per-cylinder angle-to-time conversions once per tooth
  would remove most of it.
- **SD card waits block the 1 ms loop** (up to about 1 s when a card is busy). The
  output interrupts keep running from the last targets, but the rev limiter, fuel cut
  and stall check are not refreshed meanwhile. Logging should become a state machine.
- **Heavy trigger noise** (about one stray pulse per crank turn) still costs sync on the
  wheel decoder and timing on NA. Real boards filter in hardware; input capture with a
  timer would make the timestamps independent of interrupt latency.
- **A FAT32 boot sector claiming more sectors than the card has** is believed; the card
  then refuses the writes past its end.

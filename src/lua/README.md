# src/lua - Lua scripting

`l*.c`, `l*.h`, `lua.h`, `luaconf.h`: the Lua 5.4.8 interpreter as rusEFI builds it
(`firmware/ext/lua`, and rusEFI's own `luaconf.h`: 32-bit integers, 32-bit floats), MIT
licence, see `LICENSE`. Built as standard C (`-std=c89 -DLUA_USE_C89 -DLUA_USE_JUMPTABLE=0`,
no computed goto) by `build.sh`, with its own warning set (`-Wall -Wextra -pedantic-errors`)
and no `-Wconversion`, because it is not cefi's code. The sources are those of rusEFI's
`lua.mk`, less what a controller has no use for: `lbaselib` (rusEFI does not open the base
library either), `lcorolib`, `lstrlib`, `ltablib`, `lutf8lib`, `ldblib`, `liolib`,
`loslib`, `loadlib`, `linit`. Only the math library is opened, as in rusEFI. Changes to
the interpreter sources (each marked `CEFI` in the file): `luaconf.h` sets `LUAI_MAXCCALLS` to 32 (see Stack) and formats numbers and
pointers with `ce_lua_fmt.c` (bounded: the C89 `sprintf` ignores the size, and a float of
1e36 and more overflowed Lua's buffer; also no newlib float printf and so no `malloc` on the
firmware), `lobject.c` has a 64-byte number buffer (a float of 3e38 prints 48 characters),
Lua's output hooks go to the runtime, the string-hash seed is a constant (`luai_makeseed`),
`lauxlib.c` leaves out the file and process functions and `luaL_newstate` (`CEFI_NO_OS`),
`lmathlib.c` seeds with a constant, and `ldo.c` calls `ce_lua_abort` instead of `abort`.
`./build.sh fw` checks that the ELF links no `malloc`, `_sbrk`, `_write` or stdio. The maths library uses the C library's double functions (`LUA_USE_C89` has no float
variants): a result can differ from rusEFI's float functions in the last bit, and `pow`,
`sin` and the others are software double on the Cortex-M4, slower than rusEFI's `powf`.
The rest of the interpreter is unmodified.

`ce_lua*.c`, `ce_lua*.h`: cefi's runtime and the binding surface, translated from
rusEFI's `firmware/controllers/lua/`. Start with `ce_lua.h` (the library, no engine
knowledge) and `ce_lua_eng.h` (the connection to `ce_engine`). Tests: `tests/test_lua.c`.
Build: `./build.sh test` includes it (`LUA=0` leaves it out of the host and Cortex-M4 tests); every
firmware has it. The runtime reads the tune in place (`ce_cfg`: `scriptSetting`, `scriptCurve1..6`,
`scriptTable1..4`, their names, `vinNumber`, `engineShutDownPeriod`, the CAN workaround bit; the fields
are `src/core/ce_p2_lua.h`), and only keeps its own options (`ce_lua_opt`: the script, the time limits).
`getCalibration` / `setCalibration` go through `ce_tune_find` / `ce_tune_get` / `ce_tune_set`.

Memory: the heap is what the linker script leaves (`stm32f405vg.ld`): region 0 the SRAM above the data,
region 1 the CCM above `.ccm`, first fit in region 0, as rusEFI's `lua_heap.cpp` takes the CCM leftover and
the main heap. The link asserts that both together are at least 55296 bytes (the need of an 8270-byte
dense script, measured) with the stack reserve and the margin kept. The runtime state is in the CCM. The
script is tuner page 3 (wire id 0x0400), read from its flash record in place (`ce_lua_start_reader`, zero
copy) or, with an unburned edit, from the big buffer; a burn of a new script restarts the VM at rpm 0.

Stack: Lua runs on the firmware's main stack. Its parser recurses up to `LUAI_MAXCCALLS` levels, which is
32 here (rusEFI's own Lua thread has 4096 bytes of stack, about 13 levels); a script nested deeper (about
20 functions, ifs or tables inside each other) fails to load with an error. The measured worst C stack at
32 is 8380 bytes; the firmware reserves 12288 (`ce_stack_min`) and an MPU no-access region at the bottom
of the margin turns an overrun into a fault. The armtest probe (`tests/test_lua.c`, `test_stack`) paints
the stack and runs a dense script at the nesting limit.

Time: the poll runs last in the 1 ms tick, for `poll_limit_us` (400 us default) at most, so
a script leaves 60% of the CPU to the engine loop and cannot delay the targets or make ms
time run slow. `onTick` and the CAN callbacks are resumable: they run on a coroutine and the
count hook yields it when the slice is over, the next poll goes on where it stopped (rusEFI's
RTOS preempts its Lua thread the same way). A tick counts as one invocation when it ends,
`last_cycle_us` is its whole run time, and CAN frames not yet handled stay in the ring (`rx`,
`CE_LUA_NFRAME` deep) meanwhile. Only a job that needs `job_limit_us` (1 s) of run time in all
its slices, or `budget` (200000) VM instructions, is a runaway and ends with an error
(`time limit exceeded`). Where Lua cannot yield (a C boundary) the check repeats at the next
count. A script (re)start waits until the engine is stopped (rpm 0) and has its own limit
(`start_limit_us`, 50 ms), as has the console command: they are not resumable.

Cost of the hook: with a count hook installed Lua 5.4 traces every VM instruction (+66% run
time on the Cortex-M4, measured with QEMU icount). The firmware therefore runs with
`ce_lua_use_timer`: no hook at all until a SysTick interrupt (1 ms, lowest priority,
`hw_systick_start`) calls `ce_lua_timer_isr`, which arms the hook (`lua_sethook`) of the
running thread once its slice is over; the poll disarms it again. The host tests use the
always-on hook (checks the clock every 100 instructions) and the timer mode in
`test_resumable`. No VM instruction counting happens in the timer mode (the time limit
does the job).

Messages (`print()`, script errors, tick-rate and filter messages, burnconfig not supported)
go to `ce_lua_eng.log` if set and always into `log_ring` (the last four lines, 63 characters each, `log_n`
counts them); the firmware has no console, so a debugger or a channel reads that. On the
firmware the burnconfig message therefore only lands in `log_ring`.

stopEngine(): as rusEFI's ShutdownController, a window of `engine_shutdown_s` (3 s default,
rusEFI `engineShutDownPeriod`) in which the fuel is cut while the engine turns; spark is not
cut (rusEFI's todo). `isEngineStopRequested()` is true inside the window. A new starter
engagement (cranking edge) ends it; a script that calls stopEngine() on every tick holds it.

Not supported on the firmware (stored in `rt.env` or the engine struct, nothing consumes
them): setDfcoDisabled, burnconfig (prints a message), startPwm/setPwmDuty/setPwmFreq,
setDacVoltage, canSetBaud/canSetListenMode, setAirmass, setIdleAdd/Rpm, setEtbAdd/EwgAdd,
the boost setters, spark-skip ratios, setClutch/Brake/AcRequest, selfStimulateRPM,
startCrankingEngine, getTsButtonCount/secondsSinceTsActivity (always 0), CAN bus 2 frames
(dropped, counted in tx_dropped). Script sensors (Sensor.new) are visible to scripts only.

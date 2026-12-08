# src/lua - Lua scripting

`l*.c`, `l*.h`, `lua.h`, `luaconf.h`: the Lua 5.4.8 interpreter as rusEFI builds it
(`firmware/ext/lua`, and rusEFI's own `luaconf.h`: 32-bit integers, 32-bit floats), MIT
licence, see `LICENSE`. Built as standard C (`-std=c89 -DLUA_USE_C89 -DLUA_USE_JUMPTABLE=0`,
no computed goto) by `build.sh`, with its own warning set (`-Wall -Wextra -pedantic-errors`)
and no `-Wconversion`, because it is not cefi's code. The sources are those of rusEFI's
`lua.mk`, less what a controller has no use for: `lbaselib` (rusEFI does not open the base
library either), `lcorolib`, `lstrlib`, `ltablib`, `lutf8lib`, `ldblib`, `liolib`,
`loslib`, `loadlib`, `linit`. Only the math library is opened, as in rusEFI. Changes to
the interpreter sources (each marked `CEFI` in the file): `luaconf.h` formats numbers and
pointers with `ce_lua_fmt.c` (bounded: the C89 `sprintf` ignores the size, and a float of
1e36 and more overflowed Lua's buffer; also no newlib float printf and so no `malloc` on the
firmware), `lobject.c` has a 64-byte number buffer (a float of 3e38 prints 48 characters),
Lua's output hooks go to the runtime, the string-hash seed is a constant (`luai_makeseed`),
`lauxlib.c` leaves out the file and process functions and `luaL_newstate` (`CEFI_NO_OS`),
`lmathlib.c` seeds with a constant, and `ldo.c` calls `ce_lua_abort` instead of `abort`.
`./build.sh fw` with `LUA_FW=1` checks that the ELF links no `malloc`, `_sbrk`, `_write` or
stdio. The maths library uses the C library's double functions (`LUA_USE_C89` has no float
variants): a result can differ from rusEFI's float functions in the last bit, and `pow`,
`sin` and the others are software double on the Cortex-M4, slower than rusEFI's `powf`.
The rest of the interpreter is unmodified.

`ce_lua*.c`, `ce_lua*.h`: cefi's runtime and the binding surface, translated from
rusEFI's `firmware/controllers/lua/`. Start with `ce_lua.h` (the library, no engine
knowledge) and `ce_lua_eng.h` (the connection to `ce_engine`). Tests: `tests/test_lua.c`.
Build: `./build.sh test` includes it (`LUA=0` leaves it out); the firmware takes it with
`LUA_FW=1` (see `build.sh`).

Stack: Lua runs on the firmware's main stack. Its parser recurses up to LUAI_MAXCCALLS (200)
levels; a script nested that deep needs tens of KB (about 50-64 KB measured on x86-64, 30-40 KB
estimated on the M4). `./build.sh` links the Lua firmware with `ce_stack_min = 48 KB`, which
the linker script asserts (the plain firmware keeps 4 KB). Main RAM is about 53.4 KB of .bss
plus the stack; the 48 KB Lua heap is in CCM.

Time: the poll runs last in the 1 ms tick, limited to `poll_limit_us` (400 us default), so a
runaway script leaves 60% of the CPU to the engine loop and cannot delay the targets or make
ms time run slow. A script (re)start waits until the engine is stopped (rpm 0).

Not supported on the firmware (stored in `rt.env` or the engine struct, nothing consumes
them): setDfcoDisabled, burnconfig (prints a message), startPwm/setPwmDuty/setPwmFreq,
setDacVoltage, canSetBaud/canSetListenMode, setAirmass, setIdleAdd/Rpm, setEtbAdd/EwgAdd,
the boost setters, spark-skip ratios, setClutch/Brake/AcRequest, selfStimulateRPM,
startCrankingEngine, getTsButtonCount/secondsSinceTsActivity (always 0), CAN bus 2 frames
(dropped, counted in tx_dropped). Script sensors (Sensor.new) are visible to scripts only.

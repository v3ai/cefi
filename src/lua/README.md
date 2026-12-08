# src/lua - Lua scripting

`l*.c`, `l*.h`, `lua.h`, `luaconf.h`: the Lua 5.4.8 interpreter as rusEFI builds it
(`firmware/ext/lua`, and rusEFI's own `luaconf.h`: 32-bit integers, 32-bit floats), MIT
licence, see `LICENSE`. Built as standard C (`-std=c89 -DLUA_USE_C89 -DLUA_USE_JUMPTABLE=0`,
no computed goto) by `build.sh`, with its own warning set (`-Wall -Wextra -pedantic-errors`)
and no `-Wconversion`, because it is not cefi's code. The sources are those of rusEFI's
`lua.mk`, less what a controller has no use for: `lbaselib` (rusEFI does not open the base
library either), `lcorolib`, `lstrlib`, `ltablib`, `lutf8lib`, `ldblib`, `liolib`,
`loslib`, `loadlib`, `linit`. Only the math library is opened, as in rusEFI. Changes to
rusEFI's `luaconf.h`: the ChibiOS `chsnprintf` include became `sprintf`/`snprintf`, and
Lua's output hooks (`lua_writestring`, `lua_writestringerror`) do nothing. The rest of
the interpreter is unmodified.

`ce_lua*.c`, `ce_lua*.h`: cefi's runtime and the binding surface, translated from
rusEFI's `firmware/controllers/lua/`. Start with `ce_lua.h` (the library, no engine
knowledge) and `ce_lua_eng.h` (the connection to `ce_engine`). Tests: `tests/test_lua.c`.
Build: `./build.sh test` includes it (`LUA=0` leaves it out); the firmware takes it with
`LUA_FW=1` (see `build.sh`).

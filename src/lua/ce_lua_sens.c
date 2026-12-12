/* ce_lua_sens.c - rusEFI's sensor numbering for Lua (universal C).
 * Scripts use SensorType numbers in getSensorByIndex() and the names in getSensor() (rusEFI
 * sensor_type.h, with the names magic_enum gives). The table is the core's, ce_sens.h CE_ST_*,
 * which is rusEFI's enum in rusEFI's order: this file only adapts it to the Lua library's
 * names (no second copy of the 95 names). */
#include "ce_lua.h"
#include "ce_sens.h"

P_STATIC_ASSERT(CE_LUA_NSENSOR == CE_ST_COUNT, lua_nsensor);
P_STATIC_ASSERT(CE_LUA_S_AUXANALOG1 == CE_ST_AuxAnalog1, lua_auxanalog1);
P_STATIC_ASSERT(CE_LUA_S_LUAGAUGE1 == CE_ST_LuaGauge1, lua_luagauge1);

const char *ce_lua_sensor_name(int idx)
{
    if (idx < 0 || idx >= CE_LUA_NSENSOR)
        return "Invalid";
    return ce_sens_type_name(idx);
}

int ce_lua_sensor_find(const char *name)
{
    return ce_sens_find_type(name);
}

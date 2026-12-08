/* ce_lua_sens.c - rusEFI's sensor numbering for Lua (universal C).
 * Translated from rusEFI firmware/controllers/sensors/sensor_type.h (the SensorType
 * enum) at 4185dc5, (C) rusEFI contributors, GPL v3. Scripts use these numbers in
 * getSensorByIndex() and the names in getSensor(); the table order is the enum order,
 * with the same names magic_enum gives in rusEFI. */
#include "ce_lua.h"

static const char *const sensor_names[CE_LUA_NSENSOR] = {
    "Invalid",
    "Clt",
    "Iat",
    "Rpm",
    "Map",
    "Maf",
    "AmbientTemperature",
    "OilPressure",
    "OilTemperature",
    "FuelPressureLow",
    "FuelPressureHigh",
    "FuelPressureInjector",
    "FuelTemperature",
    "Tps1",
    "Tps1Primary",
    "Tps1Secondary",
    "Tps2",
    "Tps2Primary",
    "Tps2Secondary",
    "AcceleratorPedalUnfiltered",
    "AcceleratorPedal",
    "AcceleratorPedalPrimary",
    "AcceleratorPedalSecondary",
    "DriverThrottleIntent",
    "AuxTemp1",
    "AuxTemp2",
    "Lambda1",
    "Lambda2",
    "SmoothedLambda1",
    "SmoothedLambda2",
    "WastegatePosition",
    "IdlePosition",
    "FuelEthanolPercent",
    "BatteryVoltage",
    "BarometricPressure",
    "FuelLevel",
    "VehicleSpeed",
    "WheelSlipRatio",
    "TurbochargerSpeed",
    "MapFast",
    "MapSlow",
    "InputShaftSpeed",
    "EGT1",
    "EGT2",
    "EGT3",
    "EGT4",
    "EGT5",
    "EGT6",
    "EGT7",
    "EGT8",
    "Maf2",
    "Map2",
    "MapSlow2",
    "MapFast2",
    "CompressorDischargePressure",
    "CompressorDischargeTemperature",
    "ThrottleInletPressure",
    "DetectedGear",
    "RangeInput1",
    "RangeInput2",
    "RangeInput3",
    "RangeInput4",
    "RangeInput5",
    "RangeInput6",
    "AuxAnalog1",
    "AuxAnalog2",
    "AuxAnalog3",
    "AuxAnalog4",
    "AuxAnalog5",
    "AuxAnalog6",
    "AuxAnalog7",
    "AuxAnalog8",
    "LuaGauge1",
    "LuaGauge2",
    "LuaGauge3",
    "LuaGauge4",
    "LuaGauge5",
    "LuaGauge6",
    "LuaGauge7",
    "LuaGauge8",
    "IgnKeyVoltage",
    "DashOverrideRpm",
    "DashOverrideVehicleSpeed",
    "DashOverrideClt",
    "DashOverrideBatteryVoltage",
    "AcPressure",
    "AuxLinear1",
    "AuxLinear2",
    "AuxLinear3",
    "AuxLinear4",
    "AuxSpeed1",
    "AuxSpeed2",
    "OutputShaftSpeed",
    "Tps1Unfiltered",
    "Tps2Unfiltered",
};

const char *ce_lua_sensor_name(int idx)
{
    if (idx < 0 || idx >= CE_LUA_NSENSOR)
        return "Invalid";
    return sensor_names[idx];
}

static int ieq(const char *a, const char *b)
{
    for (;; a++, b++) {
        int ca = (unsigned char)*a, cb = (unsigned char)*b;
        if (ca >= 'A' && ca <= 'Z')
            ca += 'a' - 'A';
        if (cb >= 'A' && cb <= 'Z')
            cb += 'a' - 'A';
        if (ca != cb)
            return 0;
        if (ca == 0)
            return 1;
    }
}

int ce_lua_sensor_find(const char *name)
{
    int i;

    for (i = 0; i < CE_LUA_NSENSOR; i++)
        if (ieq(sensor_names[i], name))
            return i;
    return 0;
}

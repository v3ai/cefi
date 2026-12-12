/* test_lua_rf.c - rusEFI's Lua library tests, translated by a one-off converter from
 * unit_tests/tests/lua/ at 4185dc5 (C) rusEFI contributors, GPL v3: test_lua_vag.cpp,
 * test_lua_e65.cpp, test_lua_e38.cpp, test_lua_Leiderman_Khlystov.cpp. Each rusEFI test
 * is one function: the script text is the same macros (ce_lua_lib.h) and raw strings, the
 * expected number is rusEFI's, and the check is EXPECT_NEAR_M3 (1e-3). The same tests pass
 * in rusEFI's own binary (unit_tests/build/rusefi_test, filter LuaVag*:LuaE65*:LuaE38*:
 * LuaLeiderman*). The converter is a development tool, not a build step; this file is
 * its committed output. */
#include <string.h>
#include "t.h"

#ifdef CE_LUA

#include "ce_fmath.h"
#include "ce_cfg.h"
#include "ce_lua.h"
#include "ce_lua_lib.h"

static union {
    double align;
    unsigned char b[48 * 1024];
} RFHEAP;

static ce_lua RFRT;
static ce_cfg RFCFG;
static char RFBUF[8192];

/* testLuaReturnsNumberOrNil(script).value_or(0): nil gives 0 */
static float rf_run(const char *const *p)
{
    float v = 0.0f;
    int r;

    RFBUF[0] = '\0';
    for (; *p != NULL; p++) {
        CHECK(strlen(RFBUF) + strlen(*p) < sizeof RFBUF);
        strcat(RFBUF, *p);
    }
    r = ce_lua_run_number(&RFRT, RFBUF, &v);
    if (r == 5)                      /* returned nil (any other non-number is 4: a failure) */
        return 0.0f;
    CHECK(r == 0);
    return v;
}

static void rf_near(const char *const *p, float want)
{
    float got = rf_run(p);
    float d = got - want;

    CHECK(d > -0.001f && d < 0.001f);
    t_mix_u32((p_u32)ce_f2i(got * 1000.0f));
}

static void rf_LuaVag_Checksum(void)
{
    static const char *const s0[] = {
        VAG_CHECKSUM,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = { 0xE0, 0x20, 0x20, 0x7E, 0xFE, 0xFF, 0xFF, 0x60 }\n",
        "\t\treturn xorChecksum(data, 8)\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, (float)(0x60));
}

static void rf_LuaVag_packMotor1(void)
{
    static const char *const s0[] = {
        PRINT_ARRAY,
        ARRAY_EQUALS,
        SET_TWO_BYTES_LSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tengineTorque = 15.21\n",
        "\t\trpm = 1207.1\n",
        "\t\tinnerTorqWithoutExt = 21.6\n",
        "\t\ttps = 31.6\n",
        "\t\ttorqueLoss = 9.75\n",
        "\t\trequestedTorque = 21.84\n",
        "\n",
        "\t\tcanMotor1 = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }\n",
        "\n",
        "\t\tcanMotor1[2] = engineTorque / 0.39\n",
        "\t\tsetTwoBytesLsb(canMotor1, 2, rpm / 0.25)\n",
        "\t\tcanMotor1[5] = innerTorqWithoutExt / 0.4\n",
        " \t\tcanMotor1[6] = tps / 0.4\n",
        "\t\tcanMotor1[7] = torqueLoss / 0.39\n",
        "\t\tcanMotor1[8] = requestedTorque / 0.39\n",
        "\n",
        "\t\tprint(arrayToString(canMotor1))\n",
        "\n",
        "\t\texpected = { 0x00, 0x27, 0xDC, 0x12, 0x36, 0x4F, 0x19, 0x38 }\n",
        "\t\treturn equals(canMotor1, expected)\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, (float)(0));
}

static void rf_LuaVag_unpackMotor1_engine_torq(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x27, 0x8A, 0x1A, 0x36, 0x4F, 0x19, 0x38}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tengineTorque = getBitRange(data, 8, 8) * 0.39\n",
        "\t\treturn engineTorque\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 15.21f);
}

static void rf_LuaVag_unpackMotor1_rpm(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x27, 0x8A, 0x1A, 0x36, 0x4F, 0x19, 0x38}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\trpm = getBitRange(data, 16, 16) * 0.25\n",
        "\t\treturn rpm\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 1698.5f);
}

static void rf_LuaVag_unpackMotor1_inner_torq(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x27, 0x8A, 0x1A, 0x36, 0x4F, 0x19, 0x38}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tinnerTorqWithoutExt = getBitRange(data, 32, 8) * 0.4\n",
        "\t\treturn innerTorqWithoutExt\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 21.6f);
}

static void rf_LuaVag_unpackMotor1_tps(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x27, 0x8A, 0x1A, 0x36, 0x4F, 0x19, 0x38}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\ttps = getBitRange(data, 40, 8) * 0.4\n",
        "\t\treturn tps\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 31.6f);
}

static void rf_LuaVag_unpackMotor1_torq_loss(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x27, 0x8A, 0x1A, 0x36, 0x4F, 0x19, 0x38}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\ttorqueLoss = getBitRange(data, 48, 8) * 0.39\n",
        "\t\treturn torqueLoss\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 9.75f);
}

static void rf_LuaVag_unpackMotor1_torq_req(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x27, 0x8A, 0x1A, 0x36, 0x4F, 0x19, 0x38}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\trequestedTorque = getBitRange(data, 56, 8) * 0.39\n",
        "\t\treturn requestedTorque\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 21.84f);
}

static void rf_LuaVag_packMotor3(void)
{
    static const char *const s0[] = {
        SET_BIT_RANGE_LSB_1,
        SET_BIT_RANGE_LSB_2,
        PRINT_ARRAY,
        ARRAY_EQUALS,
        SET_TWO_BYTES_LSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\ttps = 100\n",
        "\t\tiat = 25.5\n",
        "\t\tdesired_wheel_torque = 284.7\n",
        "\n",
        "\t\tcanMotor3 = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }\n",
        "\n",
        " \t\tcanMotor3[2] = (iat + 48) / 0.75\n",
        "\t\tcanMotor3[3] = tps / 0.4\n",
        "\t\tcanMotor3[5] = 0x20\n",
        "\t\tsetBitRange(canMotor3, 24, 12, math.floor(desired_wheel_torque / 0.39))\n",
        " \t\tcanMotor3[8] = tps / 0.4\n",
        "\n",
        "\t\tprint(arrayToString(canMotor3))\n",
        "\n",
        "\t\texpected = { 0x00, 0x62, 0xFA, 0xDA, 0x22, 0x00, 0x00, 0xFA }\n",
        "\t\treturn equals(canMotor3, expected)\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, (float)(0));
}

static void rf_LuaVag_unpackMotor3_tps(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x62, 0xFA, 0xDA, 0x22, 0x00, 0x00, 0xFA}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\ttps = getBitRange(data, 56, 8) * 0.40\n",
        "\t\treturn tps\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, (float)(100));
}

static void rf_LuaVag_unpackMotor3_pps(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x62, 0xFA, 0xDA, 0x22, 0x00, 0x00, 0xFA}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tpps = getBitRange(data, 16, 8) * 0.40\n",
        "\t\treturn pps\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, (float)(100));
}

static void rf_LuaVag_setBitRange(void)
{
    static const char *const s0[] = {
        PRINT_ARRAY,
        ARRAY_EQUALS,
        SET_BIT_RANGE_LSB_1,
        SET_BIT_RANGE_LSB_2,
        "\n",
        "\n",
        "\t\tfunction testFunc()\n",
        "\t\t\tdata = { 0x34, 0x56, 0x00 }\n",
        "\t\t\tsetBitRange(data, 4, 8, 0xAB)\n",
        "\n",
        "\t\t\tprint(arrayToString(data))\n",
        "\n",
        "\t\t\texpected = { 0xB4, 0x5A, 0x00 }\n",
        "\t\t\treturn equals(data, expected)\n",
        "\t\tend\n",
        "\t\t",
        NULL
    };

    static const char *const s1[] = {
        PRINT_ARRAY,
        ARRAY_EQUALS,
        SET_BIT_RANGE_LSB_1,
        SET_BIT_RANGE_LSB_2,
        "\n",
        "\n",
        "\t\tfunction testFunc()\n",
        "\t\t\tdata = { 0x00, 0x00, 0x00 }\n",
        "\t\t\tsetBitRange(data, 5, 9, 0x1FF)\n",
        "\n",
        "\t\t\tprint(arrayToString(data))\n",
        "\n",
        "\t\t\texpected = { 0xE0, 0x3F, 0x00 }\n",
        "\t\t\treturn equals(data, expected)\n",
        "\t\tend\n",
        "\t\t",
        NULL
    };

    static const char *const s2[] = {
        PRINT_ARRAY,
        ARRAY_EQUALS,
        SET_BIT_RANGE_LSB_1,
        SET_BIT_RANGE_LSB_2,
        "\n",
        "\n",
        "\t\tfunction testFunc()\n",
        "\t\t\tdata = { 0xFF, 0xFF, 0x00 }\n",
        "\t\t\tsetBitRange(data, 5, 9, 0x0)\n",
        "\n",
        "\t\t\tprint(arrayToString(data))\n",
        "\n",
        "\t\t\texpected = { 0x1F, 0xC0, 0x00 }\n",
        "\t\t\treturn equals(data, expected)\n",
        "\t\tend\n",
        "\t\t",
        NULL
    };

    rf_near(s0, (float)(0));
    rf_near(s1, (float)(0));
    rf_near(s2, (float)(0));
}

static void rf_LuaVag_unpackMotor3_iat(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x62, 0xFA, 0xDA, 0x22, 0x00, 0x00, 0xFA}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tiat = getBitRange(data, 8, 8) * 0.75 - 48\n",
        "\t\treturn iat\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 25.5f);
}

static void rf_LuaVag_unpackMotor3_desired_wheel_torque(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x00, 0x62, 0xFA, 0xDA, 0x22, 0x00, 0x00, 0xFA}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdesired_wheel_torque = getBitRange(data, 24, 12) * 0.39\n",
        "\t\treturn desired_wheel_torque\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 284.7f);
}

static void rf_LuaVag_unpackMotor6_actual_torq(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x3D, 0x54, 0x69, 0x7E, 0xFE, 0xFF, 0xFF, 0x80}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tactualTorque = getBitRange(data, 16, 8) * 0.39\n",
        "\t\treturn actualTorque\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 40.95f);
}

static void rf_LuaVag_unpackMotor6_target_torq(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x3D, 0x54, 0x69, 0x7E, 0xFE, 0xFF, 0xFF, 0x80}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\ttargetTorque = getBitRange(data, 8, 8) * 0.39\n",
        "\t\treturn targetTorque\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 32.76f);
}

static void rf_LuaVag_unpackMotor6_feedback(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x3D, 0x54, 0x69, 0x7E, 0xFE, 0xFF, 0xFF, 0x80}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tfeedbackGearbox = getBitRange(data, 40, 8) * 0.39\n",
        "\t\treturn feedbackGearbox\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, 99.45f);
}

static void rf_LuaVag_packMotor6(void)
{
    static const char *const s0[] = {
        PRINT_ARRAY,
        ARRAY_EQUALS,
        VAG_CHECKSUM,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tactualTorque = 40.95\n",
        "\t\ttargetTorque = 32.76\n",
        "\t\tfeedbackGearbox = 99.45\n",
        "\n",
        "\t\tmotor6Data = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }\n",
        "\n",
        " \t\tmotor6Data[2] = math.floor(targetTorque / 0.39)\n",
        "\t\tmotor6Data[3] = math.floor(actualTorque / 0.39)\n",
        " \t\tmotor6Data[6] = math.floor(feedbackGearbox / 0.39)\n",
        "\n",
        "\t\txorChecksum(motor6Data, 1)\n",
        "\t\tprint(arrayToString(motor6Data))\n",
        "\n",
        "\t\texpected = { 0xC2, 0x54, 0x69, 0x00, 0x00, 0xFF, 0x00, 0x00 }\n",
        "\t\treturn equals(motor6Data, expected)\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, (float)(0));
}

static void rf_LuaVag_ChecksumMotor6(void)
{
    static const char *const s0[] = {
        VAG_CHECKSUM,
        "\ndata = { 0x3D, 0x54, 0x69, 0x7E, 0xFE, 0xFF, 0xFF, 0x80}\n ",
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\treturn xorChecksum(data, 1)\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, (float)(0x3D));
}

static void rf_LuaVag_ChecksumMotor5(void)
{
    static const char *const s0[] = {
        VAG_CHECKSUM,
        "\ndata = { 0x1C, 0x08, 0xF3, 0x55, 0x19, 0x00, 0x06, 0xAD}\n ",
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\treturn xorChecksum(data, 8)\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, (float)(0xAD));
}

static void rf_LuaVag_unpackMotor5_fuel(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\ndata = { 0x1C, 0x08, 0xF3, 0x55, 0x19, 0x00, 0x06, 0xAD}\n ",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tfuelConsumption = getBitRange(data, 16, 15)\n",
        "\t\treturn fuelConsumption\n",
        "\tend\n",
        "\t",
        NULL
    };

    rf_near(s0, (float)(22003));
}

static void rf_LuaE65_Battery(void)
{
    static const char *const s0[] = {
        TWO_BYTES_LSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0xdc, 0x03, 0x00, 0x53, 0xFE, 0xD3, 0x04, 0x00}\n",
        "\t\treturn getTwoBytesLSB(data, 0, 0.0147)\n",
        "\tend",
        NULL
    };

    rf_near(s0, 14.5236f);
}

static void rf_LuaE65_testTwoBytes(void)
{
    static const char *const s0[] = {
        TWO_BYTES_LSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0xdc, 0x03}\n",
        "\t\treturn getTwoBytesLSB(data, 0, 1)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0x03dc));
}

static void rf_LuaE65_extractTorqueFromA8(void)
{
    static const char *const s0[] = {
        TWO_BYTES_LSB,
        "\n",
        "\n",
        "function testFunc()\n",
        "\tdata = { 0x42, 0x89, 0x10, 0x80, 0x10, 0x0F, 0x00, 0x60 }\n",
        "\treturn 0.5 * (getTwoBytesLSB(data, 1, 1) >> 4)\n",
        "end\n",
        "",
        NULL
    };

    rf_near(s0, (float)(0x108/2));
}

static void rf_LuaE65_Rpm(void)
{
    static const char *const s0[] = {
        TWO_BYTES_LSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x5F, 0x59, 0xFF, 0x00, 0x34, 0x0D, 0x80, 0x99}\n",
        "\t\treturn getTwoBytesLSB(data, 4, 0.25)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(845));
}

static void rf_LuaE65_gear(void)
{
    static const char *const s0[] = {
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x58}\n",
        "\t\treturn data[1] & 0xF\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(8));
}

static void rf_LuaE65_repackAA(void)
{
    static const char *const s0[] = {
        ARRAY_EQUALS,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "rpm = 673.75\n",
        "pedal = 50\n",
        "\t\tdata = {0x58, 12, 14}\n",
        "\t\texpected = {0x58, 12, 14}\n",
        "\t\treturn equals(data, expected)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0));
}

static void rf_LuaE65_gearTorque(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x9F, 0x01, 0x32, 0x20, 0x23, 0x30, 0xFF, 0x43}\n",
        "\t\treturn getBitRange(data, 12, 12)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0x320));
}

static void rf_LuaE65_offtopicTestGetBitRangeMsb(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_MSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x9F, 0x41, 0x32, 0x20, 0x23, 0x30, 0xFF, 0x43}\n",
        "\t\treturn getBitRangeMsbInternal(data, 12, 12)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0x9F4));
}

static void rf_LuaE65_offtopicTestGetBitRangeMsb2(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_MSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x70, 0x04, 0x1F}\n",
        "\t\treturn getBitRangeMsbInternal(data, 16, 16)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0x41f));
}

static void rf_LuaE65_offtopicTestSetBitRangeMsb2(void)
{
    static const char *const s0[] = {
        PRINT_ARRAY,
        ARRAY_EQUALS,
        SET_BIT_RANGE_MSB_1,
        SET_BIT_RANGE_MSB_2,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x68, 0x07}\n",
        "\t\texpected = {0x68, 0x07}\n",
        "\t\tsetBitRangeMsb(data, 8, 13, 0x807)\n",
        "\t\t     print(arrayToString(data))\n",
        "\t\t     print(arrayToString(expected))\n",
        "\t\treturn equals(data, expected)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0));
}

static void rf_LuaE65_offtopicTestSetBitRangeMsb3(void)
{
    static const char *const s0[] = {
        PRINT_ARRAY,
        ARRAY_EQUALS,
        SET_BIT_RANGE_MSB_1,
        SET_BIT_RANGE_MSB_2,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x68, 0x07}\n",
        "\t\texpected = {0x63, 0x04}\n",
        "\t\tsetBitRangeMsb(data, 8, 13, 0x304)\n",
        "\t\t     print(arrayToString(data))\n",
        "\t\t     print(arrayToString(expected))\n",
        "\t\treturn equals(data, expected)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0));
}

static void rf_LuaE65_gearTorque2(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x9F, 0x01, 0x32, 0x20, 0x23, 0x30, 0xFF, 0x43}\n",
        "\t\treturn getBitRange(data, 0, 16)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0x019F));
}

static void rf_LuaE65_getBitRangeMsbTest(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_MSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x9F, 0x01, 0x32, 0x20, 0x23, 0x67, 0x40, 0x00}\n",
        "\t\treturn getBitRangeMsbInternal(data, 6 * 8, 13)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0x740));
}

static void rf_LuaE65_setBitRangeMsbTest(void)
{
    static const char *const s0[] = {
        PRINT_ARRAY,
        ARRAY_EQUALS,
        SET_BIT_RANGE_MSB_1,
        SET_BIT_RANGE_MSB_2,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\t\t\tdata = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}\n",
        "\t\t     setBitRangeMsb(data, 6 * 8, 13, 0x740)\n",
        "    \t\texpected = {0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x40, 0x00}\n",
        "\t--\t     print(arrayToString(data))\n",
        "\t--\t     print(arrayToString(expected))\n",
        "    \t\treturn equals(data, expected)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0));
}

static void rf_LuaE65_gearTorque3(void)
{
    static const char *const s0[] = {
        GET_BIT_RANGE_LSB,
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\tdata = {0x9F, 0xDF, 0x32, 0x20, 0x23, 0x30, 0xFF, 0x43}\n",
        "\t\treturn getBitRange(data, 0, 16)\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0xDF9F));
}

static void rf_LuaE65_sumChecksum(void)
{
    static const char *const s0[] = {
        "	function bmwChecksum(canID, data, offset, length) 		checksum = canID   		for i = offset, offset + length - 1,1 		do 	   		checksum = checksum + data[i] 		end 		checksum = (checksum >> 8) + (checksum & 0xff) 		return checksum 	end ",
        "\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t    canID = 0xA8\n",
        "\t\tdata = { 0xAD, 0x05, 0xA0, 0x05, 0x0F, 0x00, 0x02 }\n",
        "\t\tchecksum = bmwChecksum(canID, data, 1, 7)\n",
        "\t\treturn checksum;\n",
        "\tend",
        NULL
    };

    rf_near(s0, (float)(0x12));
}

static void rf_LuaE38_rpm(void)
{
    static const char *const s0[] = {
        TWO_BYTES_MSB,
        "\ndata = { 0x80, 0x20, 0x29, 0x16, 0x0F, 0x40, 0x08, 0x00}\n ",
        "\n",
        "\t\tfunction testFunc()\n",
        "\t\t\trpm = getTwoBytesMSB(data, 2, 0.25)\n",
        "\t\t\treturn rpm\n",
        "\t\tend\n",
        "\t\t",
        NULL
    };

    rf_near(s0, 2629.5f);
}

static void rf_LuaE38_tps(void)
{
    static const char *const s0[] = {
        TWO_BYTES_MSB,
        "\ndata = { 0x80, 0x20, 0x29, 0x16, 0x0F, 0x40, 0x08, 0x00}\n ",
        "\n",
        "\t\tfunction testFunc()\n",
        "\t\t\ttps = data[5] * 0.3921\n",
        "\t\t\treturn tps\n",
        "\t\tend\n",
        "\t\t",
        NULL
    };

    rf_near(s0, 5.881f);
}

static void rf_LuaE38_packECMEngineStatus(void)
{
    static const char *const s0[] = {
        TWO_BYTES_MSB,
        ARRAY_EQUALS,
        PRINT_ARRAY,
        "\n",
        "tps = 5.881\n",
        "                                             \t\tfunction testFunc()\n",
        "\t\tcanEngine = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }\n",
        "\t\tcanEngine[5] = tps / 0.3921\n",
        "\n",
        "\t\t\tprint(arrayToString(canEngine))\n",
        "\t\texpected = { 0x00, 0x00, 0x00, 0x00, 0x0E, 0x00, 0x00, 0x00 }\n",
        "\t\treturn equals(canEngine, expected)\n",
        "                                             \t\tend\n",
        "                                             \t\t",
        NULL
    };

    rf_near(s0, (float)(0));
}

static void rf_LuaE38_clt(void)
{
    static const char *const s0[] = {
        TWO_BYTES_MSB,
        "\ndata = { 0x00, 0xCA, 0x69, 0x3F, 0x6A, 0x00, 0x00, 0x00}\n ",
        "\n",
        "                                             \t\tfunction testFunc()\n",
        "                                             \t\t\tclt = data[3] -40\n",
        "                                             \t\t\treturn clt\n",
        "                                             \t\tend\n",
        "                                             \t\t",
        NULL
    };

    rf_near(s0, (float)(65));
}

static void rf_LuaE38_packECMEngineCoolantTemp(void)
{
    static const char *const s0[] = {
        TWO_BYTES_MSB,
        ARRAY_EQUALS,
        PRINT_ARRAY,
        "\n",
        "clt = 65\n",
        "                                             \t\tfunction testFunc()\n",
        "\t\tcanEngine = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }\n",
        "\t\tcanEngine[3] = clt + 40\n",
        "\n",
        "\t\t\tprint(arrayToString(canEngine))\n",
        "\t\texpected = { 0x00, 0x00, 0x69, 0x00, 0x00, 0x00, 0x00, 0x00 }\n",
        "\t\treturn equals(canEngine, expected)\n",
        "                                             \t\tend\n",
        "                                             \t\t",
        NULL
    };

    rf_near(s0, (float)(0));
}

static void rf_LuaVag_LeidermaKhlystov(void)
{
    static const char *const s0[] = {
        LUA_POW,
        "\n",
        "\n",
        "\n",
        "currentRpm = 2000\n",
        "\n",
        "maxPowerHp = 148\n",
        "maxPowerRpm = 6000 \n",
        "maxTorqueNm = 147\n",
        "maxTorqueRpm = 3500\n",
        "\n",
        "\n",
        "maxPowerKw = maxPowerHp * 0.7355\n",
        "\n",
        "\n",
        "torqAtMaxPower = maxPowerKw * 9549 / maxPowerRpm\n",
        "print('torqAtMaxPower ' ..torqAtMaxPower)\n",
        "\n",
        "rpmCoef = maxPowerRpm / maxTorqueRpm\n",
        "print('rpmCoef ' ..rpmCoef)\n",
        "\n",
        "torqCoef = maxTorqueNm / torqAtMaxPower\n",
        "print('torqCoef ' ..torqCoef)\n",
        "\n",
        "torquePotential =(torqCoef -1) * 100\n",
        "zz =(100 *(rpmCoef -1) *(rpmCoef -1))\n",
        "print('torquePotential ' ..torquePotential)\n",
        "print('zz ' ..zz)\n",
        "\n",
        "ax = 1 -((torquePotential * rpmCoef *(2 - rpmCoef)) / zz)\n",
        "bx = 2 *((torquePotential * rpmCoef) / zz)\n",
        "cx =(torquePotential * rpmCoef * rpmCoef) / zz\n",
        "\n",
        "print('ax ' ..ax .. ', bx ' ..bx .. ', cx ' ..cx)\n",
        "\n",
        "rpmRatio = currentRpm / maxPowerRpm\n",
        "abcMult = ax * rpmRatio + bx * pow(rpmRatio, 2) - cx * pow(rpmRatio, 3)\n",
        "print ('abcMult ' ..abcMult)\n",
        "\n",
        "print('rpmRatio ' .. rpmRatio)\n",
        "\n",
        "LeidermanPower = maxPowerKw * abcMult\n",
        "print('LeidermanPower ' .. LeidermanPower)\n",
        "\n",
        "LeidermanTorque = (9550 * LeidermanPower) / currentRpm\n",
        "print('LeidermanTorque ' .. LeidermanTorque)\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\treturn LeidermanTorque\n",
        "\tend\n",
        "\n",
        "\t",
        NULL
    };

    rf_near(s0, 156.463f);
}

static void rf_LuaVag_LeidermaKhlystov2(void)
{
    static const char *const s0[] = {
        LUA_POW,
        "\n",
        "\n",
        "\n",
        "currentRpm = 2000\n",
        "\n",
        "maxPowerHp = 148\n",
        "maxPowerRpm = 6000 \n",
        "maxTorqueNm = 147\n",
        "maxTorqueRpm = 3500\n",
        "\n",
        "\n",
        "maxPowerKw = maxPowerHp * 0.7355\n",
        "\n",
        "\n",
        "torqAtMaxPower = maxPowerKw * 9549 / maxPowerRpm\n",
        "print('torqAtMaxPower ' ..torqAtMaxPower)\n",
        "\n",
        "rpmCoef = maxPowerRpm / maxTorqueRpm\n",
        "print('rpmCoef ' ..rpmCoef)\n",
        "\n",
        "torqCoef = maxTorqueNm / torqAtMaxPower\n",
        "print('torqCoef ' ..torqCoef)\n",
        "\n",
        "torquePotential =(torqCoef -1) * 100\n",
        "\n",
        "print('torquePotential ' ..torquePotential)\n",
        "\n",
        "ax=2-(25/torquePotential);\n",
        "bx=(50/torquePotential) - 1;\n",
        "cx=25/torquePotential;\n",
        "\n",
        "print('ax ' ..ax .. ', bx ' ..bx .. ', cx ' ..cx)\n",
        "\n",
        "rpmRatio = currentRpm / maxPowerRpm\n",
        "abcMult = ax * rpmRatio + bx * pow(rpmRatio, 2) - cx * pow(rpmRatio, 3)\n",
        "print ('abcMult ' ..abcMult)\n",
        "\n",
        "print('rpmRatio ' .. rpmRatio)\n",
        "\n",
        "LeidermanPower = maxPowerKw * abcMult\n",
        "print('LeidermanPower ' .. LeidermanPower)\n",
        "\n",
        "LeidermanTorque = (9550 * LeidermanPower) / currentRpm\n",
        "print('LeidermanTorque ' .. LeidermanTorque)\n",
        "\n",
        "\tfunction testFunc()\n",
        "\t\treturn LeidermanTorque\n",
        "\tend\n",
        "\n",
        "\t",
        NULL
    };

    rf_near(s0, 415.858f);
}

void test_lua_rf(void)
{
    ce_lua_host h;

    memset(&h, 0, sizeof h);
    ce_cfg_defaults(&RFCFG);
    {
        ce_lua_region r;

        r.p = RFHEAP.b;
        r.n = sizeof RFHEAP.b;
        ce_lua_init(&RFRT, &r, 1, &h, &RFCFG);
    }
    rf_LuaVag_Checksum();
    rf_LuaVag_packMotor1();
    rf_LuaVag_unpackMotor1_engine_torq();
    rf_LuaVag_unpackMotor1_rpm();
    rf_LuaVag_unpackMotor1_inner_torq();
    rf_LuaVag_unpackMotor1_tps();
    rf_LuaVag_unpackMotor1_torq_loss();
    rf_LuaVag_unpackMotor1_torq_req();
    rf_LuaVag_packMotor3();
    rf_LuaVag_unpackMotor3_tps();
    rf_LuaVag_unpackMotor3_pps();
    rf_LuaVag_setBitRange();
    rf_LuaVag_unpackMotor3_iat();
    rf_LuaVag_unpackMotor3_desired_wheel_torque();
    rf_LuaVag_unpackMotor6_actual_torq();
    rf_LuaVag_unpackMotor6_target_torq();
    rf_LuaVag_unpackMotor6_feedback();
    rf_LuaVag_packMotor6();
    rf_LuaVag_ChecksumMotor6();
    rf_LuaVag_ChecksumMotor5();
    rf_LuaVag_unpackMotor5_fuel();
    rf_LuaE65_Battery();
    rf_LuaE65_testTwoBytes();
    rf_LuaE65_extractTorqueFromA8();
    rf_LuaE65_Rpm();
    rf_LuaE65_gear();
    rf_LuaE65_repackAA();
    rf_LuaE65_gearTorque();
    rf_LuaE65_offtopicTestGetBitRangeMsb();
    rf_LuaE65_offtopicTestGetBitRangeMsb2();
    rf_LuaE65_offtopicTestSetBitRangeMsb2();
    rf_LuaE65_offtopicTestSetBitRangeMsb3();
    rf_LuaE65_gearTorque2();
    rf_LuaE65_getBitRangeMsbTest();
    rf_LuaE65_setBitRangeMsbTest();
    rf_LuaE65_gearTorque3();
    rf_LuaE65_sumChecksum();
    rf_LuaE38_rpm();
    rf_LuaE38_tps();
    rf_LuaE38_packECMEngineStatus();
    rf_LuaE38_clt();
    rf_LuaE38_packECMEngineCoolantTemp();
    rf_LuaVag_LeidermaKhlystov();
    rf_LuaVag_LeidermaKhlystov2();
}

#else

void test_lua_rf(void)
{
}

#endif

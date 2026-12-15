/* test_lua.c - Lua scripting: the runtime, the bindings, the classes, the heap and the
 * engine glue, with rusEFI's unit tests for them (unit_tests/tests/lua/ at 4185dc5)
 * translated: test_lua_hooks.cpp, test_lua_basic.cpp (the allocation failure tests, with
 * the fixed heap in place of the failing allocator), test_lua_debounce.cpp,
 * test_lua_vin.cpp, test_lua_with_engine.cpp, test_can_filter.cpp, test_lua_hd.cpp,
 * test_lua_ford.cpp, test_lua_honda.cpp, test_lua_kia.cpp, test_lua_nissan.cpp,
 * test_lua_canam.cpp. Numbers are rusEFI's; where a rusEFI test needs C++ or an engine
 * object cefi does not have (EngineTestHelper, GoogleTest matchers) the check is the same
 * but its set-up is this file's. Built only with CE_LUA (build.sh sets it). */
#include <string.h>
#include "t.h"
#include "ce_extdev.h"

#ifndef CE_LUA


void test_lua(void)
{
}

#else

#include "ce_lua_eng.h"
#include "ce_lua_int.h"
#include "ce_lua_lib.h"
#include "ce_fmath.h"
#include <stdio.h>

/* ---- a mock host ---- */
typedef struct mk {
    float sv[CE_LUA_NSENSOR];
    unsigned char sok[CE_LUA_NSENSOR];
    unsigned char reg[CE_LUA_NSENSOR];
    p_u32 now;
    int ntx;
    ce_lua_frame tx[8];
    int bus_tx[8];
    float cal;
    int nwarn;
    char last_print[200];
    char last_warn[200];
    int nprint;
    void (*isr)(void);          /* called after each clock advance of getSensor() */
    p_u32 cost;                 /* what a getSensor() call takes on the clock, us */
    int alarm_on;               /* host.alarm: a one-shot interrupt asked for */
    p_u32 alarm_at;
} mk;

static mk M;

static union {
    double align;
    unsigned char b[48 * 1024];
} HEAP;

static ce_lua RT;
static ce_cfg TCFG;                     /* the tune the library reads (ce_p2_lua.h fields) */
#define CFG (RT.opt)                    /* the runtime's options: script, time limits */

/* the 16-byte name of a curve, table or setting (gppwm_note_t) */
static void set_name(p_u8 *base, int i, const char *s)
{
    memset(base + i * 16, 0, 16);
    strncpy((char *)base + i * 16, s, 16);
}

static void k_alarm(void *c, p_u32 at)
{
    mk *m = (mk *)c;

    m->alarm_on = 1;
    m->alarm_at = at;
}

static p_u32 k_now(void *c)
{
    return ((mk *)c)->now;
}

static int k_sensor(void *c, int idx, float *v)
{
    mk *m = (mk *)c;

    m->now += m->cost;          /* a C call that takes time: no VM instruction to count */
    if (m->isr != NULL)
        m->isr();
    if (idx < 0 || idx >= CE_LUA_NSENSOR || !m->sok[idx])
        return 0;
    *v = m->sv[idx];
    return 1;
}

static int k_has(void *c, int idx)
{
    mk *m = (mk *)c;

    return idx > 0 && idx < CE_LUA_NSENSOR && (m->sok[idx] || m->reg[idx]);
}

static int k_sop(void *c, int idx, int op, float v)
{
    mk *m = (mk *)c;

    switch (op) {
    case CE_LUA_SOP_REGISTER: m->reg[idx] = 1; break;
    case CE_LUA_SOP_SET: m->sv[idx] = v; m->sok[idx] = 1; break;
    case CE_LUA_SOP_INVALIDATE: m->sok[idx] = 0; break;
    case CE_LUA_SOP_UNREGISTER: m->reg[idx] = 0; m->sok[idx] = 0; break;
    default: break;
    }
    return 1;
}

static int k_cget(void *c, const char *name, float *v)
{
    mk *m = (mk *)c;

    if (strcmp(name, "cranking.rpm") != 0)
        return 0;
    *v = m->cal;
    return 1;
}

static int k_cset(void *c, const char *name, float v)
{
    mk *m = (mk *)c;

    if (strcmp(name, "luaCanRxWorkaround") == 0) {
        CE_SETB(&TCFG, luaCanRxWorkaround, v > 0.5f);
        return 1;
    }
    if (strcmp(name, "enableExtendedCanBroadcast") == 0) {
        CE_SETB(&TCFG, enableExtendedCanBroadcast, v > 0.5f);
        return 1;
    }
    if (strcmp(name, "cranking.rpm") != 0)
        return 0;
    m->cal = v;
    return 1;
}

static void k_adv(void *c, int us)
{
    ((mk *)c)->now += (p_u32)us;
}

static void k_print(void *c, const char *s)
{
    mk *m = (mk *)c;

    strncpy(m->last_print, s, sizeof m->last_print - 1u);
    m->nprint++;
}

static void k_warn(void *c, const char *s)
{
    mk *m = (mk *)c;

    strncpy(m->last_warn, s, sizeof m->last_warn - 1u);
    m->nwarn++;
}

static int k_tx(void *c, int bus, const ce_lua_frame *f)
{
    mk *m = (mk *)c;

    if (m->ntx < 8) {
        m->tx[m->ntx] = *f;
        m->bus_tx[m->ntx] = bus;
        m->ntx++;
    }
    return 0;
}

static void setup(void)
{
    ce_lua_host h;

    memset(&M, 0, sizeof M);
    memset(&h, 0, sizeof h);
    h.ctx = &M;
    h.now_us = k_now;
    h.sensor = k_sensor;
    h.has_sensor = k_has;
    h.sensor_op = k_sop;
    h.config_get = k_cget;
    h.config_set = k_cset;
    h.advance_us = k_adv;
    h.alarm = k_alarm;
    h.print = k_print;
    h.warning = k_warn;
    h.can_tx = k_tx;
    M.cal = 550.0f;
    ce_cfg_defaults(&TCFG);
    {
        ce_lua_region r;

        r.p = HEAP.b;
        r.n = sizeof HEAP.b;
        ce_lua_init(&RT, &r, 1, &h, &TCFG);
    }
}

/* testLuaReturnsNumber(): 0 = ok */
static int num(const char *script, float *out)
{
    return ce_lua_run_number(&RT, script, out);
}

/* the value times 1000, rounded, for the integer checks */
static long milli(float v)
{
    return (long)ce_f2i_round(v * 1000.0f);
}

static long run_milli(const char *script)
{
    float v = 0.0f;

    if (num(script, &v) != 0)
        return -999999L;
    return milli(v);
}

static char JB[4096];

/* join up to five script pieces (a C89 compiler need not take a literal over 509 characters) */
static const char *J(const char *a, const char *b, const char *c, const char *d, const char *e)
{
    JB[0] = '\0';
    strcat(JB, a);
    if (b) strcat(JB, b);
    if (c) strcat(JB, c);
    if (d) strcat(JB, d);
    if (e) strcat(JB, e);
    return JB;
}

static void mix_str(const char *s)
{
    t_mix((const unsigned char *)s, strlen(s));
}

/* ---- tests ---- */
static void test_basic(void)
{
    float v = 0.0f;

    setup();
    EQ(run_milli("function testFunc() return 2 + 3 end"), 5000);
    EQ(run_milli("function testFunc() return 7 // 2 end"), 3000);
    EQ(run_milli("function testFunc() return 3 / 2 end"), 1500);
    /* 32-bit integers: arithmetic wraps */
    EQ(run_milli("function testFunc() local a = 2147483647 return (a + 1 < 0) and 1 or 0 end"), 1000);
    EQ(run_milli("function testFunc() return 0xFF & 0x0F end"), 15000);
    /* a script that does not parse, and one without testFunc */
    CHECK(num("function testFunc( return 1 end", &v) != 0);
    CHECK(num("x = 1", &v) != 0);
    CHECK(num("function testFunc() error('boom') end", &v) != 0);
    CHECK(num("function testFunc() return 'text' end", &v) != 0);
    /* the base library is not loaded, as in rusEFI */
    EQ(run_milli("function testFunc() return (type == nil and 1 or 0) end"), 1000);
    EQ(run_milli("function testFunc() return math.floor(2.7) + math.max(1, 4) end"), 6000);
}

static void test_strtof(void)
{
    char *end;
    const char *s = "123.45xyz";
    float f = strtof_rusefi(s, &end);

    EQ(milli(f), 123450L);
    EQ(end - s, 6);
    CHECK(strtof_rusefi("0.1", NULL) > 0.0999f && strtof_rusefi("0.1", NULL) < 0.1001f);
    /* "doesn't parse numbers in the format 1.3e5 at all" */
    f = strtof_rusefi("1.3e5", &end);
    EQ(*end, 'e');
    EQ(milli(f), 1300L);
    EQ(milli(strtof_rusefi("", &end)), 0L);
    t_mix_u32((p_u32)milli(strtof_rusefi("987.654", NULL)));
}

static void test_random(void)
{
    /* rusEFI's tinymt32, seeded 1534525: the first five numbers from firmware/util/
       tinymt32.c built on its own, times 2^24 */
    static const long want[5] = { 13959908L, 5894643L, 535270L, 15795198L, 4564980L };
    int i;

    setup();
    for (i = 0; i < 5; i++) {
        long got = (long)ce_f2i(ce_lua_random(&RT) * 16777216.0f);

        EQ(got, want[i]);
        t_mix_u32((p_u32)got);
    }
    /* a script sees it as random(): 0 <= r < 1 */
    EQ(run_milli("function testFunc() local r = random() return (r >= 0 and r < 1) and 1 or 0 end"), 1000);
}

static void test_heap(void)
{
    static union { double d; unsigned char b[4096]; } mem;
    ce_lua_heap h;
    void *a, *b, *c, *d;
    size_t total;

    ce_lua_heap_init(&h, mem.b, sizeof mem.b);
    total = ce_lua_heap_size(&h);
    EQ(ce_lua_heap_used(&h), 0);
    a = ce_lua_heap_alloc(&h, NULL, 0, 1000);
    b = ce_lua_heap_alloc(&h, NULL, 0, 1000);
    c = ce_lua_heap_alloc(&h, NULL, 0, 1000);
    CHECK(a != NULL && b != NULL && c != NULL);
    CHECK(a != b && b != c);
    CHECK(ce_lua_heap_used(&h) >= 3000);
    /* only about 1 kB left: a 2000 byte block does not fit */
    d = ce_lua_heap_alloc(&h, NULL, 0, 2000);
    CHECK(d == NULL);
    /* free the middle and the first: they merge into a block that takes the 2000 */
    (void)ce_lua_heap_alloc(&h, b, 1000, 0);
    (void)ce_lua_heap_alloc(&h, a, 1000, 0);
    d = ce_lua_heap_alloc(&h, NULL, 0, 2000);
    CHECK(d != NULL);
    /* growing keeps the contents; shrinking never fails */
    memset(d, 0x5A, 2000);
    d = ce_lua_heap_alloc(&h, d, 2000, 1500);
    CHECK(d != NULL && ((unsigned char *)d)[1499] == 0x5A);
    (void)ce_lua_heap_alloc(&h, d, 1500, 0);
    (void)ce_lua_heap_alloc(&h, c, 1000, 0);
    EQ(ce_lua_heap_used(&h), 0);
    /* everything merged again: one block of nearly the whole heap */
    d = ce_lua_heap_alloc(&h, NULL, 0, total - 16u);
    CHECK(d != NULL);
    (void)ce_lua_heap_alloc(&h, d, 0, 0);
    EQ(ce_lua_heap_used(&h), 0);
    CHECK(h.denied >= 1);
}

/* rusEFI LuaBasic.StateAllocationFailure, SetupAllocationFailure and
   SetupFailureAtEachAllocationAndRetry: the allocator that fails is a small heap here.
   Every size must end with the VM closed, the heap empty and no crash; a heap that is
   large enough must start the script. */
static void oom_init(ce_lua *r, void *mem, size_t n, const ce_lua_host *h)
{
    ce_lua_region rg;

    rg.p = mem;
    rg.n = n;
    ce_lua_init(r, &rg, 1, h, &TCFG);
}

static void test_oom(void)
{
    static union { double d; unsigned char b[40 * 1024]; } mem;
    ce_lua r;
    ce_lua_host h;
    const char *oom_script = "x = {1, 2, 3, 4, 5, 6, 7, 8}\nfunction onTick() x[1] = x[1] + 1 end\n";
    size_t sz;
    int ok_seen = 0, fail_seen = 0, ok_after_fail = 0, failed_all = 1;

    memset(&h, 0, sizeof h);
    h.ctx = &M;
    h.now_us = k_now;
    h.warning = k_warn;
    h.print = k_print;
    ce_cfg_defaults(&TCFG);
    M.nwarn = 0;
    for (sz = 0; sz <= sizeof mem.b; sz += 1024) {
        oom_init(&r, mem.b, sz, &h);
        if (ce_lua_start(&r, oom_script)) {
            ok_seen = 1;
            if (fail_seen)
                ok_after_fail = 1;
            ce_lua_poll(&r, 0);
            ce_lua_poll(&r, 10000);
        } else {
            fail_seen = 1;
            if (!r.failed)
                failed_all = 0;
        }
        ce_lua_stop(&r);
        EQ(ce_lua_heap_used(&r.heap), 0);
    }
    /* one check after the loop: the smallest heap that starts the script depends on the
       pointer size (64-bit objects are larger), so a check per failed size made the number
       of checks differ between the host and the Cortex-M4 (7 more on the host) */
    CHECK(failed_all);
    CHECK(ok_seen && fail_seen && ok_after_fail);
    CHECK(M.nwarn > 0);                               /* C6730 */
    /* size 0: lua_newstate gets nothing */
    oom_init(&r, mem.b, 0, &h);
    CHECK(!ce_lua_start(&r, oom_script));
    /* the script that allocates without end ends in an error, not in a crash */
    oom_init(&r, mem.b, 32u * 1024u, &h);
    CHECK(!ce_lua_start(&r, "t = {} for i = 1, 100000 do t[i] = {i} end"));
    EQ(ce_lua_heap_used(&r.heap), 0);
    CHECK(strstr(M.last_warn, "memory") != NULL);
    oom_init(&r, mem.b, 32u * 1024u, &h);
    CHECK(ce_lua_start(&r, "x = 1"));
    ce_lua_stop(&r);
}

static void test_hooks(void)
{
    float v = 0.0f;

    setup();
    /* TestCrc8, LuaHd2023.packet */
    EQ(run_milli("function testFunc() return crc8_j1850({0x13, 0x57, 0x13, 0x45, 0x00, 0xe8, 0x5c }, 7) end"), 0x86L * 1000L);
    EQ(run_milli("function testFunc() return crc8_j1850({0x31,0x32,0x32 }, 2) end"), 0x43L * 1000L);
    EQ(run_milli("function testFunc() return crc8_j1850({0x00, 0x00, 0x00, 0x00, 0xa0, 0x00, 0x2d }, 7) end"), 0xfcL * 1000L);
    /* LuaVin.Test: "GM123", vin(0) = 'G' */
    memset(TCFG.vinNumber, 0, sizeof TCFG.vinNumber);
    strcpy((char *)TCFG.vinNumber, "GM123");
    EQ(run_milli("function testFunc() return vin(0) end"), 0x47L * 1000L);
    EQ(run_milli("function testFunc() return vin(1) end"), 0x4DL * 1000L);
    EQ(run_milli("function testFunc() return vin(17) == nil and 1 or 0 end"), 1000);
    /* TestGetCalibration, TestSetCalibration */
    EQ(run_milli("function testFunc() return getCalibration(\"cranking.rpm\") end"), 550000L);
    EQ(run_milli("function testFunc() setCalibration(\"cranking.rpm\", 900, false) return getCalibration(\"cranking.rpm\") end"), 900000L);
    EQ(run_milli("function testFunc() return getCalibration(\"no.such\") == nil and 1 or 0 end"), 1000);
    /* TestGetSensorByIndex: index 10 invalid then 33 */
    M.sok[10] = 0;
    CHECK(num("function testFunc() return getSensorByIndex(10) end", &v) == 5);   /* nil: not a number */
    M.sok[10] = 1;
    M.sv[10] = 33.0f;
    EQ(run_milli("function testFunc() return getSensorByIndex(10) end"), 33000L);
    /* TestGetSensorByName ("CLT" is index 1) */
    M.sok[1] = 0;
    CHECK(num("function testFunc() return getSensor(\"CLT\") end", &v) == 5);
    M.sok[1] = 1;
    M.sv[1] = 33.0f;
    EQ(run_milli("function testFunc() return getSensor(\"CLT\") end"), 33000L);
    EQ(run_milli("function testFunc() return getSensor(\"clt\") end"), 33000L);
    CHECK(num("function testFunc() return getSensor(\"NoSuchSensor\") end", &v) == 3);   /* Invalid sensor type */
    EQ(run_milli("function testFunc() return hasSensor(1) and 1 or 0 end"), 1000);
    EQ(run_milli("function testFunc() return hasSensor(2) and 1 or 0 end"), 0);
    /* getAuxAnalog(i) is sensor AuxAnalog1 + i */
    M.sok[CE_LUA_S_AUXANALOG1 + 2] = 1;
    M.sv[CE_LUA_S_AUXANALOG1 + 2] = 2.5f;
    EQ(run_milli("function testFunc() return getAuxAnalog(2) end"), 2500L);
    M.sok[1] = 0;
    M.sok[10] = 0;
    /* Table3d: table 2 filled with 33, then 14 */
    {
        int i;

        for (i = 0; i < 64; i++)
            TCFG.scriptTable2[i] = 33.0f;
        EQ(run_milli("function testFunc() return table3d(2, 1000, 40) end"), 33000L);
        for (i = 0; i < 64; i++)
            TCFG.scriptTable2[i] = 14.0f;
        EQ(run_milli("function testFunc() return table3d(2, 1000, 40) end"), 14000L);
    }
    /* TestCurve: a curve named "hello", 500..570 over 0..70 */
    {
        int i;

        set_name(TCFG.scriptCurveName, 3, "hello");
        for (i = 0; i < 8; i++) {
            TCFG.scriptCurve4Bins[i] = (float)(10 * i);
            TCFG.scriptCurve4[i] = (float)(500 + 10 * i);
        }
        EQ(ce_lua_find_curve(&TCFG, "helLO"), 3);
        EQ(run_milli("function testFunc() index = findCurveIndex(\"HELLO\") return curve(index, 40) end"), 540000L);
        /* outside the bins: the end values */
        EQ(run_milli("function testFunc() return curve(4, -5) end"), 500000L);
        EQ(run_milli("function testFunc() return curve(4, 500) end"), 570000L);
        CHECK(num("function testFunc() return findCurveIndex(\"none\") end", &v) == 5);
    }
    /* findSetting and findTableIndex */
    set_name(TCFG.scriptSettingName, 2, "gain");
    TCFG.scriptSetting[2] = 7.5f;
    set_name(TCFG.scriptTableName, 1, "tbl");
    EQ(run_milli("function testFunc() return findSetting(\"gain\", 1) end"), 7500L);
    EQ(run_milli("function testFunc() return findSetting(\"other\", 1.5) end"), 1500L);
    EQ(run_milli("function testFunc() return findTableIndex(\"TBL\") end"), 2000L);
    /* LuaInterpolate */
    EQ(run_milli("function testFunc() return interpolate(1, 10, 5, 50, 3) end"), 30000L);
    CHECK(num("function testFunc() local x = interpolate(1, 10, 1, 50, 3) return x == x end", &v) == 4); /* NaN: false */
    /* TestLuaTimer */
    EQ(run_milli("function testFunc() local a = Timer.new() a:reset() return a:getElapsedSeconds() end"), 0);
    M.now = 0;
    EQ(run_milli("function testFunc() local a = Timer.new() a:reset() advanceTimeUs(250000) return a:getElapsedSeconds() end"), 250L);
    /* CanTxChannel, CanTxId, CanTxDataLength (testLuaExecString: the chunk alone) */
    CHECK(num("txCan(1, 0, 0, {0}) function testFunc() return 1 end", &v) == 0);
    CHECK(num("txCan(0, 0, 0, {0}) function testFunc() return 1 end", &v) == 1);
    CHECK(num("txCan(3, 0, 0, {0}) function testFunc() return 1 end", &v) == 1);
    CHECK(num("txCan(1, 2047, 0, {0}) function testFunc() return 1 end", &v) == 0);
    CHECK(num("txCan(1, 2048, 0, {0}) function testFunc() return 1 end", &v) == 1);
    CHECK(num("txCan(1, 536870911, 1, {0}) function testFunc() return 1 end", &v) == 0);
    CHECK(num("txCan(1, 536870912, 1, {0}) function testFunc() return 1 end", &v) == 1);
    CHECK(num("txCan(1, 0, 0, {}) function testFunc() return 1 end", &v) == 0);
    CHECK(num("txCan(1, 0, 0, {1, 2, 3, 4, 5, 6, 7, 8}) function testFunc() return 1 end", &v) == 0);
    CHECK(num("txCan(1, 0, 0, {1, 2, 3, 4, 5, 6, 7, 8, 9}) function testFunc() return 1 end", &v) == 1);
    CHECK(num("txCan(1, 0, 0, {1, 2, 3, 'hello', 5, 6}) function testFunc() return 1 end", &v) == 1);
    CHECK(num("txCan(1, 0, 0, 26) function testFunc() return 1 end", &v) == 1);
    /* the frames that did go out */
    M.ntx = 0;
    CHECK(num("txCan(2, 0x123, 0, {1, 2, 255}) txCan(0x7E0, {9, 8}) function testFunc() return 1 end", &v) == 0);
    EQ(M.ntx, 2);
    EQ(M.bus_tx[0], 1);
    EQ(M.tx[0].id, 0x123);
    EQ(M.tx[0].len, 3);
    EQ(M.tx[0].d[2], 255);
    EQ(M.bus_tx[1], 0);
    EQ(M.tx[1].id, 0x7E0);
    EQ(M.tx[1].ext, 0);
    EQ(M.tx[1].len, 2);
    /* enableCanTx(false) stops them (allowCanTx) */
    M.ntx = 0;
    CHECK(num("enableCanTx(false) txCan(1, 5, 0, {1}) function testFunc() return 1 end", &v) == 0);
    EQ(M.ntx, 0);
    /* SetDashLight */
    EQ(run_milli("function testFunc() setDashLight(0, true) setDashLight(3, true) return 1 end"), 1000);
    CHECK(num("function testFunc() setDashLight(5, true) return 1 end", &v) != 0);
    CHECK(num("function testFunc() setDashLight(-1, true) return 1 end", &v) != 0);
    /* ParkNeutral wants a real boolean */
    CHECK(num("function testFunc() setParkNeutral(0) return 1 end", &v) != 0);
    EQ(run_milli("function testFunc() setParkNeutral(true) return 1 end"), 1000);
    /* setAccelEnrichment: finite, >= 0 */
    CHECK(num("function testFunc() setAccelEnrichment(-1) return 1 end", &v) != 0);
    CHECK(num("function testFunc() setAccelEnrichment(0.5) return 1 end", &v) == 0);
    /* TsButtonCount range */
    CHECK(num("function testFunc() return getTsButtonCount(0) end", &v) != 0);
    EQ(run_milli("function testFunc() return getTsButtonCount(10) end"), 0);
    /* unsupported hooks exist and do nothing */
    EQ(run_milli("function testFunc() startPwm(0, 100, 0.5) setPwmDuty(0, 0.2) setDacVoltage(0, 1) return getFan() and 1 or 0 end"), 0);
    CHECK(num("function testFunc() setPwmDuty(8, 0.2) return 1 end", &v) != 0);
    CHECK(num("function testFunc() startPwm(0, 100, 1.5) return 1 end", &v) != 0);
    /* a print reaches the host with the LUA: prefix */
    EQ(run_milli("function testFunc() print('hi') return 1 end"), 1000);
    CHECK(strcmp(M.last_print, "LUA: hi") == 0);
    mix_str(M.last_print);
}

static void test_classes(void)
{
    float v = 0.0f;

    setup();
    /* ClassMethodsRejectInvalidReceiversAndArguments */
    CHECK(num("local timer = Timer.new() timer.reset({}) function testFunc() return 1 end", &v) != 0);
    CHECK(num("local timer = Timer.new() local pid = Pid.new(0.5, 0, 0, -10, 10) timer.getElapsedSeconds(pid) function testFunc() return 1 end", &v) != 0);
    CHECK(num("local pid = Pid.new(0.5, 0, 0, -10, 10) pid:get(nil, 7) function testFunc() return 1 end", &v) != 0);
    CHECK(num("local debounce = SignalDebounce.new(0.1) debounce:set(1) function testFunc() return 1 end", &v) != 0);
    /* a Pid with min >= max is refused (rusEFI: criticalError) */
    CHECK(num("local pid = Pid.new(0.5, 0, 0, 10, 10) function testFunc() return 1 end", &v) != 0);

    /* LuaSensor: made, set, invalidated, and gone after the VM closes */
    memset(M.sok, 0, sizeof M.sok);
    memset(M.reg, 0, sizeof M.reg);
    EQ(run_milli("function testFunc() local sens = Sensor.new(\"CLT\") sens:set(33) if getSensor(\"CLT\") ~= 33 then return 1 end sens:invalidate() if getSensor(\"CLT\") then return 2 end return 0 end"), 0);
    EQ(M.reg[1], 0);
    /* a type that already has a sensor is refused */
    M.sok[1] = 1;
    M.sv[1] = 20.0f;
    CHECK(num("function testFunc() local s = Sensor.new(\"CLT\") return 1 end", &v) != 0);
    M.sok[1] = 0;
    CHECK(num("function testFunc() local s = Sensor.new(\"Bogus\") return 1 end", &v) != 0);

    /* LuaPid */
    EQ(run_milli("function testFunc() local pid = Pid.new(0.5, 0, 0, -10, 10) "
                 "if pid:get(3, 7) ~= -2 then return 1 end "
                 "if pid:get(4, -2) ~= 3 then return 2 end "
                 "if pid:get(0, 100) ~= -10 then return 3 end "
                 "if pid:get(0, -100) ~= 10 then return 4 end return 0 end"), 0);
    /* PI with time: 10 ms steps, error 2, kp 1, ki 10: p = 2, i grows by 0.2 a step */
    EQ(run_milli("function testFunc() local pid = Pid.new(1, 10, 0, -100, 100) local r "
                 "pid:get(0, -2) advanceTimeUs(10000) r = pid:get(0, -2) advanceTimeUs(10000) "
                 "r = pid:get(0, -2) return r end"), 2400L);
    t_mix_u32((p_u32)run_milli("function testFunc() local pid = IndustrialPid.new(1, 10, 0.01, -100, 100) pid:setDerivativeFilterLoss(0.1) "
                               "pid:setAntiwindupFreq(5) local r = 0 for i = 1, 6 do advanceTimeUs(10000) r = pid:get(10, i) end return r end"));
    EQ(run_milli("function testFunc() local pid = IndustrialPid.new(1, 0, 0, -5, 5) pid:setOffset(2) return pid:get(100, 0) end"), 5000L);

    /* Biquad: a low-pass settles on a steady input and starts there */
    EQ(run_milli("function testFunc() local b = Biquad.new() b:configureLowpass(100, 5) local r for i = 1, 50 do r = b:filter(10) end return r end"), 10000L);
    CHECK(num("function testFunc() local b = Biquad.new() b:configureLowpass(100, 80) return 1 end", &v) != 0);
    t_mix_u32((p_u32)run_milli("function testFunc() local b = Biquad.new() b:configureLowpass(100, 5) b:filter(1) local r for i = 1, 20 do r = b:filter(i % 3) end return r end"));

    /* LuaDebounce.DebounceSignal (the time moves with advanceTimeUs) */
    EQ(run_milli("button = SignalDebounce.new(0.1) "
                 "function delay(seconds) advanceTimeUs(seconds*1000000) end "
                 "function testFunc() local startVal = button:get() "
                 "for i=0,10 do button:set(i % 2 == 1) if button:get() ~= startVal then return 1 end delay(0.05) end "
                 "button:set(true) delay(0.15) button:set(true) if not button:get() then return 2 end "
                 "button:set(false) delay(0.15) button:set(false) if button:get() then return 3 end return 0 end"), 0);
}

/* test_can_filter.cpp: the first filter that matches wins, in the order added */
static void test_can_filter(void)
{
    ce_lua_frame f;
    ce_lua *r;

    setup();
    r = &RT;
    memset(&f, 0, sizeof f);
    /* acceptAny: id 0, mask 0 takes everything */
    EQ(ce_lua_can_add_filter(r, 0, 0, CE_LUA_ANY_BUS, 3), 1);
    EQ(ce_lua_can_add_filter(r, 239, CE_LUA_FILTER_SPECIFIC, CE_LUA_ANY_BUS, 5), 1);
    f.id = 0;
    ce_lua_can_rx(r, 0, &f);
    f.id = 239;
    ce_lua_can_rx(r, 0, &f);
    EQ(r->rx_count, 2);
    EQ(r->rx[0].callback, 3);
    EQ(r->rx[1].callback, 3);                      /* orderOfBusinessOne */
    ce_lua_can_reset(r);
    EQ(r->rx_count, 0);
    EQ(ce_lua_can_add_filter(r, 239, CE_LUA_FILTER_SPECIFIC, CE_LUA_ANY_BUS, 5), 1);
    EQ(ce_lua_can_add_filter(r, 0, 0, CE_LUA_ANY_BUS, 3), 1);
    f.id = 0;
    ce_lua_can_rx(r, 0, &f);
    f.id = 239;
    ce_lua_can_rx(r, 0, &f);
    EQ(r->rx[0].callback, 3);
    EQ(r->rx[1].callback, 5);                      /* orderOfBusinessTwo */
    /* a bus filter */
    ce_lua_can_reset(r);
    EQ(ce_lua_can_add_filter(r, 100, CE_LUA_FILTER_SPECIFIC, 1, CE_LUA_NO_CALLBACK), 1);
    f.id = 100;
    ce_lua_can_rx(r, 0, &f);
    EQ(r->rx_count, 0);
    ce_lua_can_rx(r, 1, &f);
    EQ(r->rx_count, 1);
    /* the filter list is bounded, the frame queue too (frames dropped are counted) */
    ce_lua_can_reset(r);
    {
        int i;

        for (i = 0; i < CE_LUA_MAXFILTER; i++)
            EQ(ce_lua_can_add_filter(r, (p_u32)i, 0, CE_LUA_ANY_BUS, -1), 1);
        EQ(ce_lua_can_add_filter(r, 1, 0, CE_LUA_ANY_BUS, -1), 0);
        ce_lua_can_reset(r);
        EQ(ce_lua_can_add_filter(r, 0, 0, CE_LUA_ANY_BUS, -1), 1);
        for (i = 0; i < CE_LUA_NFRAME + 5; i++)
            ce_lua_can_rx(r, 0, &f);
        EQ(r->rx_count, CE_LUA_NFRAME);
        EQ(r->rx_dropped, 5);
    }
}

/* a script runs: onTick, tick rate, CAN callbacks, errors, reset, console command */
static void test_runtime(void)
{
    static const char *scr1 =
        "n = 0\n"
        "setTickRate(100)\n"
        "function onTick() n = n + 1 setFuelAdd(n) setTimingAdd(1.5) setTimingMult(0.5) end\n";
    static const char *scr2 =
        "got = 0\n"
        "canRxAdd(0x100)\n"
        "canRxAdd(1, 0x200, function(bus, id, dlc, data) setFuelAdd(data[1] + data[2] * 256 + bus * 1000) end)\n"
        "canRxAddMask(0x300, 0x700, function(bus, id, dlc, data) setIdleAdd(id + dlc) end)\n"
        "function onCanRx(bus, id, dlc, data) setBoostDutyAdd(id * 10 + dlc) end\n";
    ce_lua_frame f;

    setup();
    CFG.script = scr1;
    M.now = 1000;
    ce_lua_poll(&RT, M.now);                       /* starts the script, first tick due at once */
    CHECK(RT.started);
    EQ(RT.env.invocations, 1);
    EQ(milli(RT.env.fuel_add), 1000L);
    EQ(RT.env.tick_period_us, 10000);
    /* not yet */
    M.now += 9000;
    ce_lua_poll(&RT, M.now);
    EQ(RT.env.invocations, 1);
    M.now += 1000;
    ce_lua_poll(&RT, M.now);
    EQ(RT.env.invocations, 2);
    EQ(milli(RT.env.fuel_add), 2000L);
    EQ(milli(RT.env.timing_add), 1500L);
    EQ(milli(RT.env.timing_mult), 500L);
    /* the console reloads: adjustments go back to neutral, then run again */
    ce_lua_reset(&RT);
    M.now += 10000;
    ce_lua_poll(&RT, M.now);
    EQ(RT.env.invocations, 1);
    EQ(milli(RT.env.fuel_add), 1000L);
    ce_lua_stop(&RT);
    EQ(milli(RT.env.fuel_add), 0L);
    EQ(milli(RT.env.timing_mult), 1000L);
    EQ(milli(RT.env.fuel_mult), 1000L);
    EQ(RT.env.can_tx_enabled, 1);
    EQ(RT.env.tick_period_us, 5000);

    /* CAN receive */
    CFG.script = scr2;
    ce_lua_poll(&RT, 0);
    CHECK(RT.started);
    EQ(RT.nfilter, 3);
    memset(&f, 0, sizeof f);
    f.id = 0x100;
    f.len = 2;
    ce_lua_can_rx(&RT, 0, &f);                      /* the global onCanRx */
    f.id = 0x200;
    f.d[0] = 0x34;
    f.d[1] = 0x01;
    ce_lua_can_rx(&RT, 0, &f);                      /* bus 1 only: not taken on bus 0 */
    ce_lua_can_rx(&RT, 1, &f);                      /* ... taken on bus 2 (second bus) */
    f.id = 0x305;
    f.len = 3;
    ce_lua_can_rx(&RT, 0, &f);
    EQ(RT.rx_count, 3);
    ce_lua_poll(&RT, 1);
    EQ(RT.rx_count, 0);
    EQ(milli(RT.env.boost_duty_add), (0x100L * 10L + 2L) * 1000L);
    EQ(milli(RT.env.fuel_add), (0x34L + 256L + 1000L) * 1000L);   /* canRxAdd(1, ...) is bus index 0, seen as bus 1 */
    EQ(milli(RT.env.idle_add), (0x305L + 3L) * 1000L);
    ce_lua_stop(&RT);
    EQ(RT.nfilter, 0);

    /* a script with an error stays stopped until a reset (rusEFI waits for luareset) */
    M.nwarn = 0;
    CFG.script = "function onTick( end";
    ce_lua_poll(&RT, 0);
    CHECK(!RT.started && RT.failed);
    CHECK(M.nwarn >= 1);
    CFG.script = "function onTick() setFuelAdd(2) end";
    ce_lua_poll(&RT, 100000);
    CHECK(!RT.started);
    ce_lua_reset(&RT);
    ce_lua_poll(&RT, 200000);
    CHECK(RT.started);
    EQ(milli(RT.env.fuel_add), 2000L);
    /* onTick that fails is reported and does not stop the loop */
    CFG.script = "c = 0 function onTick() c = c + 1 error('bad') end";
    ce_lua_reset(&RT);
    M.nwarn = 0;
    ce_lua_poll(&RT, 300000);
    ce_lua_poll(&RT, 400000);
    EQ(M.nwarn, 2);
    EQ(RT.env.invocations, 2);
    CHECK(strstr(M.last_warn, "onTick failed") != NULL);
    /* a loop that never ends is cut off by the instruction budget (cefi has no thread) */
    CFG.script = "function onTick() while true do end end";
    ce_lua_reset(&RT);
    M.nwarn = 0;
    ce_lua_poll(&RT, 350000);
    EQ(M.nwarn, 1);
    CHECK(strstr(M.last_warn, "instruction budget exceeded") != NULL);
    CHECK(RT.started);
    CFG.script = "while true do end";
    ce_lua_reset(&RT);
    ce_lua_poll(&RT, 360000);
    CHECK(RT.failed && !RT.started);
    CHECK(strstr(M.last_warn, "instruction budget exceeded") != NULL);
    RT.budget = 3000;
    CFG.script = "n = 0 function onTick() for i = 1, 2000 do n = n + 1 end end";
    ce_lua_reset(&RT);
    M.nwarn = 0;
    ce_lua_poll(&RT, 370000);
    EQ(M.nwarn, 1);
    RT.budget = 0;                                   /* no limit: the same loop finishes */
    ce_lua_poll(&RT, 400000);
    EQ(M.nwarn, 1);
    RT.budget = 200000L;
    /* a CAN callback that fails likewise */
    CFG.script = "canRxAdd(5, function() error('x') end)";
    ce_lua_reset(&RT);
    ce_lua_poll(&RT, 500000);
    f.id = 5;
    ce_lua_can_rx(&RT, 0, &f);
    M.nwarn = 0;
    ce_lua_poll(&RT, 500001);
    EQ(M.nwarn, 1);
    EQ(RT.rx_count, 0);

    /* the console command: runs one line and reports what it returned */
    CFG.script = "v = 7";
    ce_lua_reset(&RT);
    ce_lua_poll(&RT, 600000);
    EQ(ce_lua_interactive(&RT, "return v * 2"), 1);
    EQ(ce_lua_interactive(&RT, "return 1"), 0);      /* one pending at a time */
    ce_lua_poll(&RT, 600001);
    CHECK(strstr(M.last_print, "returned integer: 14") != NULL);
    mix_str(M.last_print);
    ce_lua_interactive(&RT, "return 1 / 3");
    ce_lua_poll(&RT, 600002);
    CHECK(strstr(M.last_print, "returned number: 0.333333") != NULL);
    mix_str(M.last_print);
    ce_lua_interactive(&RT, "return nil");
    ce_lua_poll(&RT, 600003);
    CHECK(strstr(M.last_print, "returned nil") != NULL);
    ce_lua_interactive(&RT, "error('oops')");
    ce_lua_poll(&RT, 600004);
    CHECK(strstr(M.last_print, "interactive error") != NULL);
    ce_lua_stop(&RT);

    /* the CAN receive workaround needs global_can_data */
    CFG.script = "enableCanRxWorkaround() global_can_data = {} canRxAdd(7) function onCanRx(bus, id, dlc, data) setFuelAdd(data == global_can_data and 5 or 6) end";
    ce_lua_reset(&RT);
    ce_lua_poll(&RT, 0);
    CHECK(CE_B(&TCFG, luaCanRxWorkaround));
    f.id = 7;
    f.len = 1;
    ce_lua_can_rx(&RT, 0, &f);
    ce_lua_poll(&RT, 1);
    EQ(milli(RT.env.fuel_add), 5000L);
    ce_lua_stop(&RT);
    CE_SETB(&TCFG, luaCanRxWorkaround, 0);
}

/* the library snippets and the rusEFI packet tests that use them */
static void test_lib(void)
{
    /* LuaFordFocusII.PPS_low / PPS_high */
    EQ(run_milli(J(TWO_BYTES_MSB, "function testFunc() data = {0x0e, 0x8f, 0x7d, 0x90, 0x27, 0x10, 0x00, 0x7d} return getTwoBytesMSB(data, 6, 1) end", 0, 0, 0)), 0x7dL * 1000L);
    EQ(run_milli(J(TWO_BYTES_MSB, "function testFunc() data = {0x0e, 0x8f, 0x7d, 0x90, 0x27, 0x10, 0xC8, 0x80} return getTwoBytesMSB(data, 6, 1) end", 0, 0, 0)), 0xC880L * 1000L);
    /* LuaHonda idleRpm1, idleRpm2, wheelSpeed */
    EQ(run_milli(J(TWO_BYTES_MSB, "\ndata = { 0x00, 0x00, 0x08, 0x4A, 0x00, 0x00, 0x00, 0x1D}\n function testFunc() rpm = getTwoBytesMSB(data, 2, 1) return rpm end", 0, 0, 0)), 2122000L);
    EQ(run_milli(J(TWO_BYTES_MSB, "\ndata = { 0x0C, 0x01, 0x07, 0xE1, 0x80, 0x00, 0x00, 0x18}\n function testFunc() rpm = getTwoBytesMSB(data, 2, 1) return rpm end", 0, 0, 0)), 2017000L);
    NEAR(run_milli(J(TWO_BYTES_LSB, "\ndata = { 0x06, 0x7C, 0x0A, 0x09, 0x05, 0xCC, 0x00, 0x9A}\n function testFunc() speedKph = getTwoBytesLSB(data, 1, 0.01) return speedKph end", 0, 0, 0)), 26840L, 5L);
    /* LuaKia idleRpm1, packRpm, calcSumOfNibbles */
    NEAR(run_milli(J(TWO_BYTES_LSB, "\ndata = { 0x05, 0x1B, 0x7A, 0x0F, 0x1B, 0x2C, 0x00, 0x7F}\n function testFunc() rpm = getTwoBytesLSB(data, 2, 0.25) return rpm end", 0, 0, 0)), 990500L, 5L);
    EQ(run_milli(J(TWO_BYTES_MSB, ARRAY_EQUALS, SET_TWO_BYTES_LSB, PRINT_ARRAY,
                   "\nrpm = 990 function testFunc() canEngine = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } setTwoBytesLsb(canEngine, 2, 4 * rpm) "
                   "print(arrayToString(canEngine)) expected = { 0x00, 0x00, 0x78, 0x0F, 0x00, 0x00, 0x00, 0x00 } return equals(canEngine, expected) end")), 0);
    EQ(run_milli(J(HYUNDAI_SUM_NIBBLES, "\npacket = { 0x40, 0x85, 0x5F, 0x00, 0x00, 0x00, 0x00, 0xED}\n function testFunc() return hyundaiSumNibbles(packet, 0xD) end", 0, 0, 0)), 0xEL * 1000L);
    /* LuaNissan wheelSpeed, rpm */
    NEAR(run_milli(J(TWO_BYTES_MSB, "\ndata = { 0x19, 0x6c, 0x19, 0x68, 0x0e, 0xb0, 0x37, 0x81}\n function testFunc() engineTorque = getTwoBytesMSB(data, 0, 0.005) return engineTorque end", 0, 0, 0)), 32540L, 10L);
    NEAR(run_milli(J(TWO_BYTES_LSB, "\ndata = { 0x63, 0x00, 0x00, 0x1B, 0x01, 0xCC, 0x00, 0x70}\n function testFunc() engineTorque = getTwoBytesLSB(data, 3, 3.15) return engineTorque end", 0, 0, 0)), 891450L, 20L);
    /* canam: ecu102_1, bytes, bytes2, ecu102_4 */
    EQ(run_milli(J(VAG_CHECKSUM, "function testFunc() data = { 0x16, 0xca, 0x0d, 0x70, 0x4d, 0xad, 0x04, 0x45 } return xorChecksum(data, 8) end", 0, 0, 0)), 0x45L * 1000L);
    EQ(run_milli(J(TWO_BYTES_MSB, "function testFunc() data = {0x00, 0x00, 0x00, 0x00, 0x01, 0xc7, 0x00, 0xc6} return getTwoBytesMSB(data, 4, 1) end", 0, 0, 0)), 455000L);
    EQ(run_milli(J(TWO_BYTES_MSB, "function testFunc() data = {0x00, 0x00, 0x04, 0xa2, 0x02, 0x6c, 0x00, 0x00} return getTwoBytesMSB(data, 2, 1) end", 0, 0, 0)), 1186000L);
    EQ(run_milli(J(VAG_CHECKSUM, "function testFunc() data = {0x00, 0x00, 0x0e, 0x6a, 0x53, 0xac, 0x06, 0} return xorChecksum(data, 8) end", 0, 0, 0)), 0x9dL * 1000L);
    /* the bit range snippets (rusEFI's test_bit_range.cpp numbers, through Lua) */
    EQ(run_milli(J(GET_BIT_RANGE_LSB, "function testFunc() local d = {0xAA, 0xBB, 0xCC, 0xDD} return getBitRange(d, 4, 8) end", 0, 0, 0)), 0xBAL * 1000L);
    EQ(run_milli(J(SET_BIT_RANGE_LSB_1, SET_BIT_RANGE_LSB_2, "function testFunc() local d = {0, 0, 0, 0} setBitRange(d, 4, 8, 0xAB) return d[1] * 256 + d[2] end", 0, 0)), (0xB0L * 256L + 0x0AL) * 1000L);
}

/* the engine glue: sensors, outputs, calibration, CAN, adjustments applied */
static ce_cfg ECFG;
static ce_engine EENG;
static ce_lua_eng GL;
static union { double d; unsigned char b[32 * 1024]; } GHEAP;

static ce_tune ETUNE;

/* the Lua heap of the engine tests: one region, or two (the F405's shape) */
static void gl_init(p_u32 (*clk)(void))
{
    ce_lua_region r;

    ce_tune_init(&ETUNE, &ECFG);
    r.p = GHEAP.b;
    r.n = sizeof GHEAP.b;
    ce_lua_eng_init(&GL, &EENG, &ETUNE, &r, 1, clk);
}

static int egl_run(const char *script, float *out)
{
    return ce_lua_run_number(&GL.rt, script, out);
}

static long egl_milli(const char *script)
{
    float v = 0.0f;

    if (egl_run(script, &v) != 0)
        return -999999L;
    return milli(v);
}

static unsigned lua_dac[2];
static void lua_dac_put(void *ctx, int drv, unsigned v)
{
    (void)ctx;
    lua_dac[drv] = v;
}

static void test_engine_glue(void)
{
    ce_can_frame cf, out[4];
    float v = 0.0f;
    p_u32 fuel0, seq0;
    p_s32 adv0;

    ce_cfg_defaults(&ECFG);
    ce_engine_init(&EENG, &ECFG);
    gl_init(NULL);
    EENG.clt10 = 853;
    EENG.iat10 = 321;
    EENG.rpm = 2500;
    EENG.map10 = 987;
    EENG.tps10 = 125;
    EENG.vbat = 13800;
    EENG.speed10 = 600;
    EENG.mv[CE_AN_AUX1] = 2500;
    EENG.status = CE_ST_RUNNING;
    GL.ms = 5000;
    EQ(egl_milli("function testFunc() return getSensor('CLT') end"), 85300L);
    EQ(egl_milli("function testFunc() return getSensor('Iat') end"), 32100L);
    EQ(egl_milli("function testFunc() return getSensor('Rpm') end"), 2500000L);
    EQ(egl_milli("function testFunc() return getSensor('Map') end"), 98700L);
    EQ(egl_milli("function testFunc() return getSensor('Tps1') end"), 12500L);
    EQ(egl_milli("function testFunc() return getSensor('BatteryVoltage') end"), 13800L);
    EQ(egl_milli("function testFunc() return getSensor('VehicleSpeed') end"), 60000L);
    EQ(egl_milli("function testFunc() return getAuxAnalog(0) end"), 2500L);
    CHECK(egl_run("function testFunc() return getSensor('Lambda1') end", &v) == 5);     /* no reading: nil */
    EENG.status |= CE_ST_CLT_FAIL;
    CHECK(egl_run("function testFunc() return getSensor('CLT') end", &v) == 5);
    EENG.status = (p_u32)(EENG.status & ~CE_ST_CLT_FAIL);
    EQ(egl_milli("function testFunc() return getEngineState() end"), 2000L);
    /* getOutput() reads the output channel by name */
    EQ(egl_milli("function testFunc() return getOutput('rpm') end"), 2500000L);
    EQ(egl_milli("function testFunc() return getOutput('clt') end"), 85300L);
    EQ(egl_milli("function testFunc() return getOutput('vbat') end"), 13800L);
    CHECK(egl_run("function testFunc() return getOutput('nope') end", &v) == 5);
    /* SENT and the DAC through the external devices: none, then a SENT input without a frame (NaN) and with one */
    EQ(egl_milli("function testFunc() return getSentValue(1) end"), 0L);
    {
        static ce_extdev xd;
        static ce_xd_io io;
        static const int nib[7] = {0, 1, 2, 3, 6, 5, 4};        /* 0x123 and 0x456 (least significant nibble first) */
        int i, k, r = 0;

        memset(&xd, 0, sizeof(xd));
        memset(&io, 0, sizeof(io));
        io.dac_put = lua_dac_put;
        ECFG.dacOutputPins2 = 3;
        ce_xd_start(&xd, &EENG, &io);
        EENG.xd = &xd;
        EQ(egl_milli("function testFunc() local v = getSentValue(1) return v ~= v and 1 or 0 end"), 1000L);
        EQ(egl_milli("function testFunc() local a, b = getSentValues(1) return a + b end"), 0L);
        for (k = 0; k < 4; k++) {
            (void)ce_xd_sent(&xd, 0, 56u * 252u, 0, 0u);
            for (i = 0; i < 7; i++)
                (void)ce_xd_sent(&xd, 0, (p_u32)(12 + nib[i]) * 252u, 0, 0u);
            r = ce_xd_sent(&xd, 0, (p_u32)(12 + ce_sent_crc4(0x01236540UL)) * 252u, 0, 0u);
        }
        EQ(r, 1);
        EQ(egl_milli("function testFunc() return getSentValue(1) end"), 0x123 * 1000L);
        EQ(egl_milli("function testFunc() local a, b = getSentValues(1) return b end"), 0x456 * 1000L);
        EQ(egl_milli("function testFunc() local v = getSentValue(2) return v ~= v and 1 or 0 end"), 1000L);
        EQ(egl_milli("function testFunc() setDacVoltage(1, 1.5) setDacVoltage(0, 1.5) return 1 end"), 1000L);
        EQ(lua_dac[1], 2047);
        EQ(lua_dac[0], 0);
        EENG.xd = 0;
    }
    /* a script's own sensor wins, and times out after 100 ms */
    EQ(egl_milli("function testFunc() local s = Sensor.new('Tps2') s:set(0.95) return getSensor('Tps2') end"), 950L);
    CHECK(egl_run("function testFunc() return getSensor('Tps2') end", &v) == 5);       /* gone with the VM */
    /* calibration by the tune's field names */
    EQ(egl_milli("function testFunc() return getCalibration('cylinders') end"), 4000L);
    /* a layout field (the cylinder count) is refused: the engine restarts for it, a script cannot */
    EQ(egl_milli("function testFunc() setCalibration('cylinders', 6, false) return getCalibration('cylinders') end"), 4000L);
    EQ(ECFG.cylinders, 4);
    /* a value the tune check refuses (inj_flow 50..3000) is refused, an allowed one applied */
    EQ(egl_milli("function testFunc() setCalibration('inj_flow', 10, false) return getCalibration('inj_flow') end"), 212000L);
    EQ(ECFG.inj_flow, 212);
    EQ(egl_milli("function testFunc() setCalibration('inj_flow', 300, true) return getCalibration('inj_flow') end"), 300000L);
    EQ(ECFG.inj_flow, 300);
    ECFG.inj_flow = 212;
    EQ(GL.config_version, 1);
    EQ(egl_milli("function testFunc() setCalibration('trigger_offset', -12.5, false) return getCalibration('trigger_offset') end"), -12500L);
    EQ(ECFG.trigger_offset, -125);
    EQ(egl_milli("function testFunc() return getGlobalConfigurationVersion() end"), 1000L);
    ECFG.cylinders = 4;
    /* CAN: a script sends, the platform collects */
    CHECK(egl_run("txCan(1, 0x7E8, 0, {1, 2, 3}) function testFunc() return 1 end", &v) == 0);
    EQ(ce_lua_eng_can_tx(&GL, out, 4), 1);
    EQ(out[0].id, 0x7E8);
    EQ(out[0].len, 3);
    EQ(out[0].d[1], 2);
    EQ(ce_lua_eng_can_tx(&GL, out, 4), 0);
    /* a frame in: a script reads it (the scripts start with the engine stopped) */
    EENG.rpm = 0;
    GL.rt.opt.script = "canRxAdd(0x321, function(bus, id, dlc, data) setFuelAdd(data[1]) end)";
    ce_lua_eng_poll(&GL, 1000, 1);
    memset(&cf, 0, sizeof cf);
    cf.id = 0x321;
    cf.len = 1;
    cf.d[0] = 9;
    ce_lua_eng_can_rx(&GL, 0, &cf);
    ce_lua_eng_poll(&GL, 2000, 2);
    EQ(milli(GL.rt.env.fuel_add), 9000L);
    /* what a script sets is applied to the targets of the pass */
    GL.rt.opt.script = "function onTick() setFuelMult(1.5) setTimingAdd(2) setTimingMult(0.5) setIgnDisabled(true) end";
    ce_lua_reset(&GL.rt);
    ce_lua_eng_poll(&GL, 3000, 3);
    EENG.next.fuel_us = 4000UL;
    EENG.next.seq_us = 4000UL;
    EENG.next.batch_us = 2000UL;
    EENG.next.adv = 2000L;
    EENG.next.spark_cut = 0;
    fuel0 = EENG.next.fuel_us;
    seq0 = EENG.next.seq_us;
    adv0 = EENG.next.adv;
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_us, fuel0 * 3UL / 2UL);
    EQ(EENG.next.seq_us, seq0 * 3UL / 2UL);
    EQ(EENG.next.batch_us, 3000UL);
    EQ(EENG.next.adv, adv0 / 2 + 200);
    EQ(EENG.next.spark_cut, 1);
    t_mix_u32((p_u32)EENG.next.fuel_us);
    t_mix_u32((p_u32)EENG.next.adv);
    /* a fuel add in grams: converted with the injector flow of the tune */
    GL.rt.opt.script = "function onTick() setFuelAdd(0.01) end";
    ce_lua_reset(&GL.rt);
    ce_lua_eng_poll(&GL, 4000, 4);
    EENG.next.fuel_us = 4000UL;
    EENG.next.seq_us = 4000UL;
    EENG.next.batch_us = 2000UL;
    ce_lua_eng_apply(&GL);
    /* inj_flow 212 cc/min, fuel_density 740 g/L: 6e10 / (212 * 740) = 382457 us per gram,
       so 0.01 g is 3824.6 us: 4000 + 3824.6 = 7824 (truncated); batch: 2000 + 3824.6 */
    EQ(EENG.next.fuel_us, 7824UL);
    EQ(EENG.next.seq_us, 7824UL);
    EQ(EENG.next.batch_us, 5824UL);
    t_mix_u32((p_u32)EENG.next.fuel_us);
    /* a script that sets nothing changes nothing, to the last microsecond */
    GL.rt.opt.script = "function onTick() end";
    ce_lua_reset(&GL.rt);
    ce_lua_eng_poll(&GL, 5000, 5);
    EENG.next.fuel_us = 123457UL;
    EENG.next.seq_us = 123457UL;
    EENG.next.batch_us = 61729UL;
    EENG.next.adv = 1234L;
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_us, 123457UL);
    EQ(EENG.next.batch_us, 61729UL);
    EQ(EENG.next.adv, 1234L);
    ce_lua_stop(&GL.rt);
    /* stopped: nothing is applied */
    EENG.next.fuel_us = 4000UL;
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_us, 4000UL);
}

/* ---- the adjustments clamped and applied before the injector model ---- */
static void egl_tick(const char *script, p_u32 now)
{
    p_u32 rpm = EENG.rpm;

    GL.rt.opt.script = script;
    ce_lua_reset(&GL.rt);
    EENG.rpm = 0;                      /* a start waits for a stopped engine */
    ce_lua_eng_poll(&GL, now, now / 1000u);
    EENG.rpm = rpm;
}

static void next_set(p_u32 fuel, p_s32 adv)
{
    EENG.next.fuel_us = fuel;
    EENG.next.seq_us = fuel;
    EENG.next.batch_us = (fuel + 1u) / 2u;
    EENG.next.adv = adv;
    EENG.next.cranking = 0;
    EENG.next.fuel_cut = 0;
    EENG.next.spark_cut = 0;
}

static void test_apply(void)
{
    p_u32 base_pulse, p8000, p4000;

    /* what a script sets is clamped to the ranges the engine guarantees: the interrupt does
       signed arithmetic on them (an infinite or NaN float must not reach it) */
    egl_tick("function onTick() setTimingAdd(1/0) end", 10000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.adv, 6000L);
    egl_tick("function onTick() setTimingAdd(-1/0) end", 20000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.adv, -2000L);
    egl_tick("function onTick() setTimingMult(10^30) end", 30000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.adv, 6000L);
    egl_tick("function onTick() setTimingMult(0 - 10^30) end", 40000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.adv, -2000L);
    egl_tick("function onTick() setTimingAdd(0/0) end", 50000);     /* NaN counts as neutral */
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.adv, 2000L);
    egl_tick("function onTick() setTimingMult(1/0) setTimingAdd(0 - 1/0) end", 55000);   /* inf - inf */
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.adv, 0L);
    egl_tick("function onTick() setFuelMult(10^30) end", 60000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_us, 100000UL);
    EQ(EENG.next.seq_us, 100000UL);
    EQ(EENG.next.batch_us, 100000UL);
    egl_tick("function onTick() setFuelAdd(1/0) end", 70000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_us, 100000UL);
    egl_tick("function onTick() setFuelMult(0/0) end", 80000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_us, 4000UL);
    EQ(EENG.next.seq_us, 4000UL);
    egl_tick("function onTick() setFuelMult(0 - 5) end", 90000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_us, 0UL);

    /* the fuel add per injection: 0.001 g is 382.5 us; batch squirts get the full add each */
    egl_tick("function onTick() setFuelAdd(0.001) end", 100000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_us, 4382UL);
    EQ(EENG.next.seq_us, 4382UL);
    EQ(EENG.next.batch_us, 2382UL);
    /* cranking: the cranking mass is adjusted too (rusEFI's getInjectionMass covers it) */
    egl_tick("function onTick() setFuelMult(1.5) end", 110000);
    next_set(4000UL, 2000L);
    EENG.next.cranking = 1;
    EENG.fx.crank_us = 6000UL;
    EENG.next.crank_us = 6000UL;
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.crank_us, 9000UL);

    /* with the injector's small-pulse correction: the multiplier acts on the mass, the pulse
       model after it (pulse(base * m), not pulse(base) * m); the add likewise */
    ECFG.inj_nl_mode = CE_INJNL_POLY;
    ECFG.inj_nl_below = 8000;
    ECFG.inj_poly0 = 5000;
    ECFG.inj_poly1 = 3000;
    ECFG.inj_poly2 = -2000;
    p4000 = ce_fx_pulse(&EENG, 4000UL);
    p8000 = ce_fx_pulse(&EENG, 8000UL);
    CHECK(p8000 != 2UL * p4000);             /* the model is not linear: the test means something */
    t_mix_u32((p_u32)p4000);
    t_mix_u32((p_u32)p8000);
    egl_tick("function onTick() setFuelMult(2) end", 120000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_us, 8000UL);
    EQ(EENG.next.seq_us, p8000);
    EQ(EENG.next.batch_us, ce_fx_pulse(&EENG, 4000UL));   /* half * 2 */
    egl_tick("function onTick() setFuelAdd(0.001) end", 130000);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    base_pulse = ce_fx_pulse(&EENG, 4382UL);
    EQ(EENG.next.seq_us, base_pulse);
    CHECK(base_pulse != p4000 + 382UL);      /* not pulse(base) + add */
    EQ(EENG.next.batch_us, ce_fx_pulse(&EENG, 2382UL));
    ECFG.inj_nl_mode = CE_INJNL_NONE;
    ce_lua_stop(&GL.rt);
}

/* the formatter behind tostring, concatenation and print: exact "%.7f", never over the buffer */
typedef struct fcase {
    float v;
    const char *s7, *s6;
} fcase;

static void test_fmt(void)
{
    static const fcase tab[] = {
        { 0.0f, "0.0000000", "0.000000" },
        { 1.0f, "1.0000000", "1.000000" },
        { -1.0f, "-1.0000000", "-1.000000" },
        { 0.1f, "0.1000000", "0.100000" },
        { 0.33333334f, "0.3333333", "0.333333" },
        { 123456.789f, "123456.7890625", "123456.789062" },
        { 16777216.0f, "16777216.0000000", "16777216.000000" },
        { 3.4028235e38f, "340282346638528859811704183484516925440.0000000", "340282346638528859811704183484516925440.000000" },
        { 1.9f * 1.7014118e38f, "323268244518409619559871792270729543680.0000000", "323268244518409619559871792270729543680.000000" },
        { 1e-7f, "0.0000001", "0.000000" },
        { 5e-8f, "0.0000001", "0.000000" },
        { 0.99999999f, "1.0000000", "1.000000" },
        { 0.5f, "0.5000000", "0.500000" },
        { 8388608.5f, "8388608.0000000", "8388608.000000" },
        { 100.25f, "100.2500000", "100.250000" },
        { 1e-8f, "0.0000000", "0.000000" },
        { 1e10f, "10000000000.0000000", "10000000000.000000" },
        { 2.5e-7f, "0.0000002", "0.000000" },
        { 0.12345675f, "0.1234567", "0.123457" },
        { -4e-7f, "-0.0000004", "-0.000000" },
        { 0.00000015f, "0.0000002", "0.000000" },
        { 1.4e-45f, "0.0000000", "0.000000" },
        { 9999999.9f, "10000000.0000000", "10000000.000000" },
        { 0.0000000501f, "0.0000001", "0.000000" },
        { 2.5f, "2.5000000", "2.500000" },
        { 0.99999995f, "0.9999999", "1.000000" }
    };
    char b[80], g[16];
    size_t i;
    int n;

    /* the strings are glibc's printf("%.7f") / ("%.6f") of the same floats */
    for (i = 0; i < sizeof tab / sizeof tab[0]; i++) {
        n = ce_lua_fmt_fixed(b, sizeof b, tab[i].v, 7);
        CHECK(strcmp(b, tab[i].s7) == 0);
        EQ(n, (long)strlen(tab[i].s7));
        n = ce_lua_fmt_fixed(b, sizeof b, tab[i].v, 6);
        CHECK(strcmp(b, tab[i].s6) == 0);
        mix_str(b);
    }
    /* never beyond the size given: 8 bytes hold 7 characters and the NUL */
    memset(g, 'X', sizeof g);
    n = ce_lua_fmt_num(g, 8, 3.4028235e38f);
    EQ(n, 7);
    CHECK(strcmp(g, "3402823") == 0);
    EQ(g[8], 'X');
    memset(g, 'X', sizeof g);
    n = ce_lua_fmt_num(g, 1, 1.5f);
    EQ(n, 0);
    EQ(g[0], 0);
    EQ(g[1], 'X');
    memset(g, 'X', sizeof g);
    n = ce_lua_fmt_int(g, 4, -123456L);
    EQ(n, 3);
    CHECK(strcmp(g, "-12") == 0);
    EQ(g[4], 'X');
    n = ce_lua_snprintf(g, 6, "ab%dcd%s", 42, "xyz");
    EQ(n, 5);
    CHECK(strcmp(g, "ab42c") == 0);
    n = ce_lua_fmt_int(b, sizeof b, -2147483647L - 1L);
    CHECK(strcmp(b, "-2147483648") == 0);

    /* in Lua: a float of 1e36 and more used to overflow the 44-byte buffer of tostring */
    setup();
    EQ(run_milli("function testFunc() local x = 2^127 * 1.9 local s = x .. '' return #s end"), 47000L);
    EQ(run_milli("function testFunc() local x = 2^127 * 1.9 local s = 'v=' .. x .. '!' return #s end"), 50000L);
    EQ(run_milli("function testFunc() local s = (1/0) .. '' return #s end"), 3000L);       /* inf */
    EQ(run_milli("function testFunc() local s = (0 - 1/0) .. '' return #s end"), 4000L);   /* -inf */
    EQ(run_milli("function testFunc() local s = (0/0) .. '' return #s end"), 3000L);       /* nan */
    EQ(run_milli("function testFunc() local s = (1/3) .. '' return #s end"), 9000L);       /* 0.3333333 */
    EQ(run_milli("function testFunc() local s = 12 .. '' return #s end"), 2000L);
    EQ(run_milli("function testFunc() local s = 3.0 .. '' return #s end"), 9000L);        /* 3.0000000 */
    EQ(run_milli("function testFunc() local s = (2^40) .. '' return #s end"), 21000L);     /* 1099511627776.0000000 */
    EQ(run_milli("function testFunc() local s = 2^31 .. '' return #s end"), 18000L);       /* 2147483648.0000000 */
    EQ(run_milli("function testFunc() local s = 12 .. ' ' .. -1.5 return #s end"), 13000L);
}

/* the wall-clock limit: a loop of C calls has few VM instructions, but takes time */
static void test_time_limit(void)
{
    p_u32 t0;

    setup();
    M.cost = 500;
    CFG.poll_limit_us = 2000;
    CFG.start_limit_us = 50000;
    CFG.script = "function onTick() while true do getSensor('Rpm') end end";
    M.now = 1000;
    t0 = M.now;
    CFG.job_limit_us = 100000;
    ce_lua_poll(&RT, M.now);                        /* starts, onTick is due at once */
    /* the slice is over: onTick is suspended (it is a job, not an error) ... */
    EQ(M.nwarn, 0);
    EQ(RT.job, 2);
    EQ(RT.env.invocations, 0);
    CHECK(M.now - t0 >= 2000u);                     /* ... it ran up to the limit ... */
    CHECK(M.now - t0 <= 2000u + 40u * 500u);        /* ... and not far past it */
    /* ... and it goes on at each poll, until the limit of the whole job: that is the error */
    while (M.nwarn == 0 && M.now - t0 < 2000000u)
        ce_lua_poll(&RT, M.now);
    CHECK(strstr(M.last_warn, "time limit exceeded") != NULL);
    CHECK(RT.env.last_cycle_us >= 100000u && RT.env.last_cycle_us <= 100000u + 40u * 500u);
    EQ(RT.env.max_cycle_us, RT.env.last_cycle_us);
    EQ(RT.env.invocations, 1);
    t_mix_u32(RT.env.last_cycle_us);
    ce_lua_stop(&RT);

    /* a limit of 0 is none: then the instruction budget stops a loop that takes no time */
    setup();
    CFG.poll_limit_us = 0;
    CFG.script = "function onTick() while true do end end";
    M.now = 1000;
    ce_lua_poll(&RT, M.now);
    CHECK(strstr(M.last_warn, "instruction budget exceeded") != NULL);
    ce_lua_stop(&RT);

    /* the cycle time is measured on the clock: three calls of 500 us */
    setup();
    M.cost = 500;
    CFG.script = "function onTick() getSensor('Rpm') getSensor('Rpm') getSensor('Rpm') end";
    M.now = 1000;
    ce_lua_poll(&RT, M.now);
    EQ(RT.env.last_cycle_us, 1500);
    ce_lua_stop(&RT);

    /* the start: compiling and running the chunk has its own limit */
    setup();
    M.cost = 500;
    CFG.start_limit_us = 3000;
    CFG.script = "while true do getSensor('Rpm') end";
    M.now = 1000;
    CHECK(ce_lua_start(&RT, CFG.script) == 0);
    CHECK(strstr(M.last_warn, "time limit exceeded") != NULL);
    ce_lua_stop(&RT);

    /* advanceTimeUs is not run time (the unit-test clock jumps) */
    setup();
    CFG.start_limit_us = 3000;
    EQ(run_milli("function testFunc() advanceTimeUs(1000000) return 1 end"), 1000L);
}

static void test_defaults(void)
{
    static ce_cfg c;

    /* engine_configuration.cpp: setDefaultScriptParameters and setDefaultEngineConfiguration;
       setLinearCurve(bins, 20, 120, 10) over 8 cells, setRpmTableBin = setRpmBin(800, 7000) */
    ce_cfg_defaults(&c);
    CHECK(CE_B(&c, enableExtendedCanBroadcast));   /* default_base_engine.cpp: true */
    CHECK(!CE_B(&c, luaCanRxWorkaround));
    EQ(c.scriptTable1LoadBins[0], 20);
    EQ(c.scriptTable1LoadBins[1], 30);
    EQ(c.scriptTable1LoadBins[2], 50);
    EQ(c.scriptTable1LoadBins[3], 60);
    EQ(c.scriptTable1LoadBins[4], 80);
    EQ(c.scriptTable1LoadBins[5], 90);
    EQ(c.scriptTable1LoadBins[6], 110);
    EQ(c.scriptTable1LoadBins[7], 120);
    EQ(c.scriptTable3LoadBins[3], 60);
    EQ(c.scriptTable1RpmBins[0], 650);          /* idle - 150 */
    EQ(c.scriptTable1RpmBins[1], 800);
    EQ(c.scriptTable1RpmBins[2], 1700);         /* step: efiRound(6200 / 6, 50) - 150 = 900 */
    EQ(c.scriptTable1RpmBins[6], 5300);
    EQ(c.scriptTable1RpmBins[7], 7000);
    /* scriptTable4: 10 RPM bins, step efiRound(6200 / 8, 50) - 150 = 650 */
    EQ(c.scriptTable4RpmBins[0], 650);
    EQ(c.scriptTable4RpmBins[1], 800);
    EQ(c.scriptTable4RpmBins[2], 1450);
    EQ(c.scriptTable4RpmBins[8], 5350);
    EQ(c.scriptTable4RpmBins[9], 7000);
    /* script curves: bins 0..100 precision 1; curve 1 values 0..100, curve 2 values 30..170 */
    EQ(milli(c.scriptCurve1Bins[0]), 0L);
    EQ(milli(c.scriptCurve1Bins[1]), 7000L);   /* 100 / 15 = 6.67 */
    EQ(milli(c.scriptCurve1Bins[2]), 13000L);
    EQ(milli(c.scriptCurve1Bins[15]), 100000L);
    EQ(milli(c.scriptCurve1[1]), 7000L);
    EQ(milli(c.scriptCurve1[15]), 100000L);
    EQ(milli(c.scriptCurve2[0]), 30000L);
    EQ(milli(c.scriptCurve2[1]), 39000L);   /* 30 + 140 / 15 = 39.33 */
    EQ(milli(c.scriptCurve2[15]), 170000L);
    EQ(milli(c.scriptCurve3Bins[1]), 14000L);  /* 100 / 7 = 14.29 */
    EQ(milli(c.scriptCurve3Bins[7]), 100000L);
    EQ(milli(c.scriptCurve3[3]), 0L);
    EQ(milli(c.scriptCurve6Bins[7]), 100000L);
    EQ(milli(c.engineShutDownPeriod), 3000L);   /* default_base_engine.cpp */
    EQ(c.vinNumber[0], 0);
    EQ(c.scriptCurveName[0], 0);
    t_mix_u32((p_u32)c.scriptTable4RpmBins[8]);

    setup();
    EQ(run_milli("function testFunc() return getCanBaudRate(1) end"), 6000L);
    EQ(run_milli("function testFunc() return getCanBaudRate(2) end"), 6000L);
    /* curve 2 at 50: bins 47 and 53, values 95 and 105 */
    EQ(run_milli("function testFunc() return curve(2, 50) end"), 100000L);
}

static void test_reseed_and_misc(void)
{
    float a = 0.0f, b = 0.0f;
    ce_lua_frame f;

    /* rusEFI seeds tinymt32 (1534525) at every VM start: the sequence restarts after a reset */
    setup();
    CHECK(num("function testFunc() random() random() return random() end", &a) == 0);
    CHECK(num("function testFunc() random() random() return random() end", &b) == 0);
    EQ(ce_f2i(a * 16777216.0f), ce_f2i(b * 16777216.0f));
    EQ(ce_f2i(a * 16777216.0f), 535270L);   /* the third number of test_random's sequence */

    /* a mask with the top bit set (-1 in Lua's 32-bit integers) is kept unsigned */
    CHECK(ce_lua_start(&RT, "canRxAddMask(0x123, 0xFFFFFFFF, function(bus, id, dlc, data) end)") == 1);
    EQ(RT.nfilter, 1);
    CHECK(RT.filter[0].mask == 0xFFFFFFFFUL);
    CHECK(RT.filter[0].id == 0x123UL);
    memset(&f, 0, sizeof f);
    f.id = 0x123;
    f.len = 1;
    ce_lua_can_rx(&RT, 0, &f);
    EQ(RT.rx_count, 1);
    f.id = 0x80000123UL;
    ce_lua_can_rx(&RT, 0, &f);
    EQ(RT.rx_count, 1);
    ce_lua_stop(&RT);

    /* getAuxAnalog with any integer: an index outside the inputs gives nil, no overflow */
    setup();
    CHECK(num("function testFunc() return getAuxAnalog(2147483647) end", &a) == 5);
    CHECK(num("function testFunc() return getAuxAnalog(0 - 2147483647 - 1) end", &a) == 5);
    CHECK(num("function testFunc() return getAuxAnalog(8) end", &a) == 5);
    CHECK(num("function testFunc() return getAuxAnalog(0 - 1) end", &a) == 5);
}

/* rusEFI's table3d(): bilinear over the script table's bins. The table is a plane,
   z = 10 * RPM index + load index, so the interpolation has a closed form (rusEFI's
   interpolate3d gives the same for a plane) */
static void test_table3d(void)
{
    int x, y;

    setup();
    for (y = 0; y < 8; y++)
        for (x = 0; x < 8; x++)
            TCFG.scriptTable1[y * 8 + x] = (float)(10 * x + y);
    /* bins: RPM 650 800 1700 2600 3500 4400 5300 7000; load 20 30 50 60 80 90 110 120 */
    EQ(run_milli("function testFunc() return table3d(1, 1250, 40) end"), 16500L);      /* 1.5, 1.5 */
    NEAR(run_milli("function testFunc() return table3d(1, 3000, 70) end"), 37944L, 2L); /* 3.444, 3.5 */
    EQ(run_milli("function testFunc() return table3d(1, 100, 10) end"), 0L);            /* below both: the corner */
    EQ(run_milli("function testFunc() return table3d(1, 9000, 200) end"), 77000L);      /* above both */
    EQ(run_milli("function testFunc() return table3d(1, 800, 30) end"), 11000L);        /* on a node */
    EQ(run_milli("function testFunc() return table3d(1, 7000, 20) end"), 70000L);
}

/* rusEFI tests of lua, util and pid that need the library's classes */
static float rf_pid_series(int k, int loss_mode)
{
    char s[700];
    float v = 0.0f;

    /* PidIndustrial against rusEFI's test_pid.cpp pidIndustrial: P = I = D = 1 over 0..100,
       period 1 ms, which Pid::getOutput limits to 5 ms (GET_PERIOD_LIMITED); the Lua class takes the time between get() calls: 5 ms here */
    sprintf(s, "function testFunc() local p = IndustrialPid.new(1, 1, 1, 0, 100) "
               "p:setDerivativeFilterLoss(%s) p:setAntiwindupFreq(%s) local r = {} "
               "for i = 1, 3 do advanceTimeUs(5000) r[i] = p:get(1, 0) end return r[%d] end",
            loss_mode == 1 ? "0.01" : (loss_mode == 2 ? "0.1" : "0"),
            loss_mode == 3 ? "0.1" : "0", k);
    if (num(s, &v) != 0)
        return -999.0f;
    return v;
}

static int rel(float got, float want, float ulps)
{
    float d = got - want;
    float tol = want < 0.0f ? -want : want;

    tol = tol * ulps * 1.1920929e-7f;
    return (d < 0.0f ? -d : d) <= tol;
}

static void test_rf_classes(void)
{
    float v = 0.0f;
    setup();
    /* LuaPid.Offset, LuaSensor.Timeout, LuaBasic.MathLib / MathLibFloor */
    EQ(run_milli("function testFunc() pid = Pid.new(2, 0, 0, -100, 100) pid:setOffset(20) return pid:get(20, 21) end"), 18000L);
    CHECK(num("function testFunc() cltSensor = Sensor.new(\"clt\") cltSensor:setTimeout(3000) end", &v) == 5);   /* returns nil */
    EQ(run_milli("function testFunc() return math.min(3, 1, 2) end"), 1000L);
    EQ(run_milli("function testFunc() return math.floor(3.2) end"), 3000L);
    /* util.luaBiQuad100_1 and 100_10 (EPS2D = 0.01); 1000_01 is a fatal error in rusEFI */
    CHECK(num("function testFunc() local b = Biquad.new() b:configureLowpass(100, 1) return b:filter(25) end", &v) == 0);
    CHECK(v > 24.99f && v < 25.01f);
    CHECK(num("function testFunc() local b = Biquad.new() b:configureLowpass(100, 1) b:filter(25) return b:filter(20) end", &v) == 0);
    CHECK(v > 24.99f && v < 25.01f);
    CHECK(num("function testFunc() local b = Biquad.new() b:configureLowpass(100, 1) b:filter(25) b:filter(20) return b:filter(20) end", &v) == 0);
    CHECK(v > 24.97f && v < 24.99f);
    CHECK(num("function testFunc() local b = Biquad.new() b:configureLowpass(100, 1) b:filter(25) b:filter(20) b:filter(20) return b:filter(20) end", &v) == 0);
    CHECK(v > 24.93f && v < 24.95f);
    CHECK(num("function testFunc() local b = Biquad.new() b:configureLowpass(100, 10) b:filter(25) return b:filter(20) end", &v) == 0);
    CHECK(v > 24.68f && v < 24.70f);
    CHECK(num("function testFunc() local b = Biquad.new() b:configureLowpass(100, 10) b:filter(25) b:filter(20) return b:filter(20) end", &v) == 0);
    CHECK(v > 23.73f && v < 23.75f);
    CHECK(num("function testFunc() local b = Biquad.new() b:configureLowpass(1000, 0.1) return 1 end", &v) != 0);   /* EXPECT_FATAL_ERROR */

    /* util.pidIndustrial: with no extra features the first output is clamped, and equal
       to the plain Pid's; then the derivative filter loss and the anti-windup */
    CHECK(rel(rf_pid_series(1, 0), 100.0f, 4.0f));
    CHECK(num("function testFunc() local a = IndustrialPid.new(1, 1, 1, 0, 100) local b = Pid.new(1, 1, 1, 0, 100) "
              "a:setDerivativeFilterLoss(0) a:setAntiwindupFreq(0) "
              "for i = 1, 11 do advanceTimeUs(5000) local x = a:get(1, 0) local y = b:get(1, 0) "
              "if x ~= y then return i end end return 0 end", &v) == 0);
    EQ(milli(v), 0L);
    CHECK(rel(rf_pid_series(1, 1), 67.671669f, 4.0f));
    CHECK(rel(rf_pid_series(2, 1), 45.4544487f, 4.0f));
    CHECK(rel(rf_pid_series(3, 1), 30.6446342f, 4.0f));
    t_mix_u32((p_u32)milli(rf_pid_series(1, 1)));
    v = rf_pid_series(1, 2);
    CHECK(v > 10.5287f && v < 10.5289f);
    v = rf_pid_series(2, 2);
    CHECK(v > 10.0802f && v < 10.0804f);
    v = rf_pid_series(3, 2);
    CHECK(v > 9.6533f && v < 9.6535f);
    CHECK(rel(rf_pid_series(1, 3), 100.0f, 4.0f));
    v = rf_pid_series(2, 3);
    CHECK(v > 0.9594f && v < 0.9596f);
    t_mix_u32((p_u32)milli(v));
}

/* LuaBasic.ProtectedNonStringError and ScriptSourceMemory */
static int raise_number(lua_State *L)
{
    (void)L;
    lua_pushinteger(L, 42);
    return lua_error(L);
}

static void test_rf_basic(void)
{
    lua_State *L;
    ce_lua_heap hp;
    int before, after;
    lua_Debug info;
    static char src[8000];
    size_t n = 7900, i;

    /* a numeric error object is reported without allocating (lua_tostring would) */
    setup();
    CHECK(ce_lua_start(&RT, "x = 1") == 1);
    CHECK(ce_lua_pcall(&RT, raise_number, NULL, "callback failed") == 0);
    EQ(RT.heap.denied, 0);
    EQ(lua_gettop(RT.L), 0);
    CHECK(M.nwarn >= 1);
    ce_lua_stop(&RT);
    EQ(ce_lua_heap_used(&RT.heap), 0);

    /* comments of a near-limit script do not become a second copy of its source in the heap */
    ce_lua_heap_init(&hp, HEAP.b, sizeof HEAP.b);
    L = lua_newstate(ce_lua_heap_alloc, &hp);
    CHECK(L != NULL);
    if (L == NULL)
        return;
    strcpy(src, "--");
    for (i = 0; i < n; i++)
        src[2u + i] = 'x';
    strcpy(src + 2u + n, "\nfunction onTick() end");
    lua_gc(L, LUA_GCCOLLECT, 0);
    before = lua_gc(L, LUA_GCCOUNT, 0) * 1024 + lua_gc(L, LUA_GCCOUNTB, 0);
    CHECK(luaL_loadbufferx(L, src, strlen(src), "@script.lua", "t") == LUA_OK);
    CHECK(lua_pcall(L, 0, 0, 0) == LUA_OK);
    lua_gc(L, LUA_GCCOLLECT, 0);
    after = lua_gc(L, LUA_GCCOUNT, 0) * 1024 + lua_gc(L, LUA_GCCOUNTB, 0);
    CHECK(after - before < 1024);
    lua_getglobal(L, "onTick");
    memset(&info, 0, sizeof info);
    CHECK(lua_getinfo(L, ">S", &info) != 0);
    CHECK(strcmp(info.source, "@script.lua") == 0);
    EQ(info.linedefined, 2);
    EQ(hp.denied, 0);
    lua_close(L);

}

/* test_lua_bit_range_msb.cpp: setBitRangeMsb / getBitRangeMsbInternal round trips */
static void rf_msb(int start, int len, long val)
{
    char s[256];

    sprintf(s, "function testFunc() data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00} "
               "setBitRangeMsb(data, %d, %d, %ld) return getBitRangeMsbInternal(data, %d, %d) end",
            start, len, val, start, len);
    EQ(run_milli(J(SET_BIT_RANGE_MSB_1, SET_BIT_RANGE_MSB_2, GET_BIT_RANGE_MSB, "\n", s)), val * 1000L);
}

static void test_rf_msb(void)
{
    setup();
    rf_msb(24, 4, 0xB);
    rf_msb(24, 7, 0x59);
    rf_msb(24, 8, 0xB3);
    rf_msb(24, 10, 0x2C9);
    rf_msb(24, 9, 0x173);
    rf_msb(22, 8, 0xB3);
    rf_msb(22, 9, 0x167);
    rf_msb(23, 8, 0xB3);
}

/* ---- review fixes: stopEngine, CAN bus 2, configured sensors, live fields, the poll limit ---- */
static p_u32 CLK;
static p_u32 clk_step(void)
{
    CLK += 50u;                       /* every look at the clock costs 50 us */
    return CLK;
}

static void test_engine_safety(void)
{
    ce_can_frame out[4];
    float v = 0.0f;
    p_u32 t0, worst;
    int i;

    ce_cfg_defaults(&ECFG);
    ce_engine_init(&EENG, &ECFG);
    gl_init(NULL);
    EENG.rpm = 0;
    /* stopEngine(): rusEFI's ShutdownController: the fuel is cut (the spark is not, as in
       rusEFI) while the engine turns, for engineShutDownPeriod = 3 s, not for good */
    EQ(milli(ECFG.engineShutDownPeriod), 3000L);
    egl_tick("function onTick() if not done then stopEngine() done = true end "
             "setLuaGauge(1, isEngineStopRequested() and 1 or 0) end", 1000000UL);
    EQ(GL.rt.stop_requested, 1);
    EQ(milli(GL.rt.env.gauge[0]), 1000L);
    EENG.rpm = 3000;
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_cut, 1);
    EQ(EENG.next.spark_cut, 0);
    EQ(EENG.next.fuel_us, 4000UL);          /* the pulse itself is untouched */
    /* 2.9 s on: still inside the window, for the script too */
    ce_lua_eng_poll(&GL, 3900000UL, 3900);
    EQ(milli(GL.rt.env.gauge[0]), 1000L);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_cut, 1);
    /* 3.1 s on: over; the engine fires again and the script sees it */
    ce_lua_eng_poll(&GL, 4100000UL, 4100);
    EQ(milli(GL.rt.env.gauge[0]), 0L);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_cut, 0);
    EQ(GL.rt.stop_requested, 0);
    /* nothing to cut at rpm 0 */
    egl_tick("function onTick() stopEngine() end", 5000000UL);
    EENG.rpm = 0;
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_cut, 0);
    /* a script that calls it on every tick holds the cut for as long as it likes */
    EENG.rpm = 3000;
    {
        p_u32 t;
        int held = 1;

        for (t = 5000000UL; t < 20000000UL; t += 500000UL) {
            ce_lua_eng_poll(&GL, t, t / 1000u);
            next_set(4000UL, 2000L);
            ce_lua_eng_apply(&GL);
            if (!EENG.next.fuel_cut)
                held = 0;
        }
        EQ(held, 1);
    }
    /* The window is cancelled by the starter engaging (rusEFI cancelStop() from
       doStartCranking: startCrankingEngine()), NOT by next.cranking: cefi derives that from
       rpm (rpm < crank_rpm), so it rises while the engine coasts down inside the window. */
    egl_tick("function onTick() if not done then stopEngine() done = true end end", 30000000UL);
    EENG.rpm = 3000;
    {
        p_u32 t, r;
        int held = 1;

        /* the coast-down: 3000 rpm falling 1500 rpm/s through crank_rpm; next.cranking = 1
           as ce_engine sets it below it; the cut holds until 3.0 s after the call */
        for (t = 30000000UL; t < 33000000UL; t += 50000UL) {
            r = 3000u - (p_u32)((t - 30000000UL) / 1000u) * 3u / 2u;
            EENG.rpm = r > 0u ? r : 1u;
            ce_lua_eng_poll(&GL, t, t / 1000u);
            next_set(4000UL, 2000L);
            EENG.next.cranking = EENG.rpm < 400u && EENG.rpm > 0u;
            ce_lua_eng_apply(&GL);
            if (!EENG.next.fuel_cut)
                held = 0;
        }
        EQ(held, 1);
        EQ(GL.rt.stop_requested, 1);
    }
    EENG.rpm = 1;
    ce_lua_eng_poll(&GL, 33100000UL, 33100);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_cut, 0);              /* over after 3 s */
    /* startCrankingEngine() inside the window cancels it, once */
    egl_tick("function onTick() if not done then stopEngine() done = true end end", 40000000UL);
    EENG.rpm = 3000;
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_cut, 1);
    egl_tick("function onTick() startCrankingEngine() end", 41000000UL);   /* a restart: the window survives it */
    ce_lua_eng_poll(&GL, 41100000UL, 41100);
    EQ(GL.rt.stop_requested, 0);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_cut, 0);
    /* a Lua restart inside the window keeps it (rusEFI: ShutdownController is not Lua's) */
    egl_tick("function onTick() if not done then stopEngine() done = true end end", 50000000UL);
    EQ(GL.rt.stop_requested, 1);
    egl_tick("function onTick() end", 51000000UL);
    EQ(GL.rt.stop_requested, 1);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_cut, 1);
    ce_lua_eng_poll(&GL, 53100000UL, 53100);
    next_set(4000UL, 2000L);
    ce_lua_eng_apply(&GL);
    EQ(EENG.next.fuel_cut, 0);
    EQ(EENG.next.spark_cut, 0);
    EENG.rpm = 0;

    /* txCan: bus 1 (index 0) is sent, bus 2 is dropped and counted, not sent on bus 1 */
    GL.tx_dropped = 0;
    CHECK(egl_run("txCan(1, 0x100, 0, {1}) txCan(2, 0x200, 0, {2}) function testFunc() return 1 end", &v) == 0);
    EQ(ce_lua_eng_can_tx(&GL, out, 4), 1);
    EQ(out[0].id, 0x100);
    EQ(GL.tx_dropped, 1UL);

    /* a built-in sensor without an input does not exist: a script can provide it */
    ECFG.vss_ppkm = 0;
    ECFG.lambda_src = CE_LAM_NONE;
    EENG.speed10 = 600;
    CHECK(egl_run("function testFunc() return getSensor('VehicleSpeed') end", &v) == 5);
    EQ(egl_milli("function testFunc() return hasSensor(36) and 1 or 0 end"), 0L);
    EQ(egl_milli("function testFunc() return hasSensor(26) and 1 or 0 end"), 0L);
    EQ(egl_milli("function testFunc() local s = Sensor.new('VehicleSpeed') s:set(88) return getSensor('VehicleSpeed') end"), 88000L);
    ECFG.vss_ppkm = 4000;
    EQ(egl_milli("function testFunc() return hasSensor(36) and 1 or 0 end"), 1000L);
    EQ(egl_milli("function testFunc() return getSensor('VehicleSpeed') end"), 60000L);
    CHECK(egl_run("function testFunc() local s = Sensor.new('VehicleSpeed') return 1 end", &v) != 0);   /* configured: refused */

    /* setCalibration of a live field is a tuner write: the tune's live version moves, which is what
       tells the platform; one that is refused (out of range, held) leaves it */
    {
        p_u32 lv = ETUNE.live_ver;

        EQ(egl_milli("function testFunc() setCalibration('trigger_offset', 3, false) return getCalibration('trigger_offset') end"), 3000L);
        CHECK(ETUNE.live_ver != lv);
        lv = ETUNE.live_ver;
        EQ(egl_milli("function testFunc() setCalibration('inj_flow', 10, false) return 1 end"), 1000L);   /* held: out of range */
        CHECK(ETUNE.live_ver == lv);
    }

    /* a start (the first, or a luareset) waits while the engine turns */
    ce_lua_stop(&GL.rt);
    GL.rt.opt.script = "function onTick() setFuelMult(2) end";
    GL.rt.failed = 0;
    EENG.rpm = 1500;
    ce_lua_eng_poll(&GL, 10000, 10);
    EQ(GL.rt.started, 0);
    EENG.rpm = 0;
    ce_lua_eng_poll(&GL, 11000, 11);
    EQ(GL.rt.started, 1);
    EENG.rpm = 1500;
    ce_lua_reset(&GL.rt);                  /* the running VM stays until the engine stops */
    ce_lua_eng_poll(&GL, 20000, 20);
    EQ(GL.rt.started, 1);
    EQ(GL.rt.needs_reset, 1);
    ce_lua_stop(&GL.rt);

    /* the default limit: a runaway script at the fastest tick rate takes at most
       poll_limit_us (400) of each poll (plus the one clock step the check is late by) */
    EQ(GL.rt.opt.poll_limit_us, 400UL);
    gl_init(clk_step);
    GL.rt.opt.script = "setTickRate(2000) function onTick() while true do getSensor('Rpm') end end";
    EENG.rpm = 0;
    worst = 0;
    for (i = 0; i < 20; i++) {
        p_u32 now = 1000000u + (p_u32)i * 1000u;   /* the host's time base is the clock's */

        CLK = now;
        ce_lua_eng_poll(&GL, now, (p_u32)i);
        if (i == 0)
            continue;                       /* the start and its time limit */
        t0 = CLK - now;
        if (t0 > worst)
            worst = t0;
    }
    CHECK(worst >= 400u);                   /* it did run to the limit ... */
    CHECK(worst <= 400u + 50u * 8u);        /* ... and no further than the clock steps allow */
    /* every poll went on with onTick for its limit; it never ends (the error comes at
       job_limit_us of run time, 1 s) so the tick is still the same one */
    EQ(GL.rt.job, 2);
    EQ(GL.rt.env.invocations, 0);
    EQ(GL.rt.failed, 0);
    t_mix_u32(worst);
    ce_lua_stop(&GL.rt);
}

/* ---- resumable jobs: a long onTick goes on at the next poll, CAN frames wait ---- */
static void isr_hook(void)
{
    ce_lua_timer_isr(&RT);                 /* as the 1 ms interrupt would, here at each slow call */
}

static void test_resumable(void)
{
    ce_lua_frame f;
    int i, polls;
    p_u32 now;

    /* an onTick of about 3 slices: three frames, each after 30 slow calls (30 x 20 us =
       600 us); the poll limit is 400 us. Every frame is sent, once, and the tick counts
       once, with its whole run time */
    setup();
    M.cost = 20;
    CFG.script = "function onTick() for i = 1, 3 do for j = 1, 30 do getSensor('Rpm') end "
                 "txCan(1, 0x100 + i, 0, {i}) end end";
    now = 1000000UL;
    M.now = now;
    for (polls = 1; polls < 30; polls++) {
        ce_lua_poll(&RT, now);
        if (RT.env.invocations != 0)
            break;
        EQ(RT.job, 2);                              /* suspended, not failed */
        now += 1000;
        M.now = now;
    }
    CHECK(polls >= 3);
    CHECK(polls <= 8);
    EQ(RT.env.invocations, 1);
    EQ(M.nwarn, 0);
    EQ(M.ntx, 3);
    EQ(M.tx[0].id, 0x101);
    EQ(M.tx[1].id, 0x102);
    EQ(M.tx[2].id, 0x103);
    CHECK(RT.env.last_cycle_us >= 1800u);           /* the run time of all the slices */
    CHECK(RT.env.last_cycle_us < 2600u);
    EQ(RT.job, 0);
    t_mix_u32((p_u32)polls);
    t_mix_u32(RT.env.last_cycle_us);
    /* the next tick is scheduled from the end of this one, and runs the same way */
    M.ntx = 0;
    now += 10000;
    M.now = now;
    for (polls = 0; polls < 30 && RT.env.invocations < 2; polls++) {
        ce_lua_poll(&RT, now);
        now += 1000;
        M.now = now;
    }
    EQ(RT.env.invocations, 2);
    EQ(M.ntx, 3);
    ce_lua_stop(&RT);

    /* a loop that never ends is still an error, after job_limit_us of run time in all */
    setup();
    M.cost = 50;
    CFG.job_limit_us = 5000;
    CFG.script = "function onTick() while true do getSensor('Rpm') end end";
    now = 1000000UL;
    M.now = now;
    for (polls = 1; polls < 40; polls++) {
        ce_lua_poll(&RT, now);
        if (M.nwarn != 0)
            break;
        now += 1000;
        M.now = now;
    }
    CHECK(polls >= 3);                              /* it was given several slices ... */
    CHECK(polls < 40);                              /* ... and then stopped */
    CHECK(strstr(M.last_warn, "time limit exceeded") != NULL);
    EQ(RT.env.invocations, 1);
    CHECK(RT.env.last_cycle_us >= 5000u);
    EQ(RT.job, 0);
    CHECK(RT.started);
    ce_lua_stop(&RT);

    /* a CAN burst: the callbacks run as many as the slice allows per poll, the rest wait in
       the ring (none dropped), in order; a callback longer than a slice is suspended too */
    setup();
    M.cost = 100;
    CFG.script = "n = 0 ids = {} canRxAdd(0x100, function(bus, id, dlc, data) "
                 "getSensor('Rpm') getSensor('Rpm') getSensor('Rpm') n = n + 1 ids[n] = data[1] end) "
                 "canRxAdd(0x200, function(bus, id, dlc, data) "
                 "for j = 1, 12 do getSensor('Rpm') end n = n + 1 ids[n] = data[1] end) "
                 "setTickRate(1000000) function onTick() end";
    now = 1000000UL;
    M.now = now;
    ce_lua_poll(&RT, now);                          /* the start; the first tick runs */
    EQ(RT.env.invocations, 1);
    for (i = 0; i < 6; i++) {
        memset(&f, 0, sizeof f);
        f.id = i < 4 ? 0x100u : 0x200u;
        f.len = 1;
        f.d[0] = (unsigned char)(10 + i);
        ce_lua_can_rx(&RT, 0, &f);
    }
    EQ(RT.rx_count, 6);
    now += 1000;
    M.now = now;
    ce_lua_poll(&RT, now);
    CHECK(RT.rx_count > 0);                         /* the slice ended before the ring did */
    EQ(RT.rx_dropped, 0);
    for (polls = 0; polls < 40 && (RT.rx_count > 0 || RT.job != 0); polls++) {
        now += 1000;
        M.now = now;
        ce_lua_poll(&RT, now);
    }
    EQ(RT.rx_count, 0);
    EQ(RT.job, 0);
    EQ(RT.rx_dropped, 0);
    EQ(RT.rx_total, 6);
    EQ(M.nwarn, 0);
    /* every callback ran to its end, in the order the frames came */
    lua_getglobal(RT.L, "n");
    EQ(lua_tointeger(RT.L, -1), 6);
    lua_pop(RT.L, 1);
    for (i = 0; i < 6; i++) {
        lua_getglobal(RT.L, "ids");
        lua_rawgeti(RT.L, -1, i + 1);
        EQ(lua_tointeger(RT.L, -1), 10 + i);
        lua_pop(RT.L, 2);
    }
    ce_lua_stop(&RT);

    /* the timer mode: no count hook at all until the interrupt arms it; the same long tick
       finishes, and a runaway still stops */
    setup();
    ce_lua_use_timer(&RT, 1);
    M.isr = isr_hook;
    M.cost = 20;
    CFG.job_limit_us = 5000;
    CFG.script = "function onTick() for i = 1, 3 do for j = 1, 30 do getSensor('Rpm') end "
                 "txCan(1, 0x100 + i, 0, {i}) end end";
    now = 1000000UL;
    M.now = now;
    ce_lua_poll(&RT, now);
    EQ(lua_gethookmask(RT.L), 0);
    for (polls = 1; polls < 30 && RT.env.invocations == 0; polls++) {
        now += 1000;
        M.now = now;
        ce_lua_poll(&RT, now);
        EQ(lua_gethookmask(RT.co), 0);              /* disarmed after each slice */
    }
    CHECK(polls >= 3);
    EQ(RT.env.invocations, 1);
    EQ(M.ntx, 3);
    EQ(M.nwarn, 0);
    CFG.script = "function onTick() while true do getSensor('Rpm') end end";
    ce_lua_reset(&RT);
    M.nwarn = 0;
    for (polls = 0; polls < 40 && M.nwarn == 0; polls++) {
        now += 10000;
        M.now = now;
        ce_lua_poll(&RT, now);
    }
    CHECK(polls < 40);
    CHECK(strstr(M.last_warn, "time limit exceeded") != NULL);
    EQ(lua_gethookmask(RT.co), 0);
    M.isr = NULL;
    ce_lua_stop(&RT);
}

/* ---- the timer mode ends a slice at its limit; a CAN burst cannot starve the tick ---- */
static p_u32 PT_next, PT_period;

/* the interrupts after each clock advance: a periodic one (period PT_period, 0 = none) and
   the one-shot alarm the library asks for (host.alarm) */
static void timer_model(void)
{
    if (M.alarm_on && (p_u32)(M.now - M.alarm_at) <= 0x7FFFFFFFUL) {
        M.alarm_on = 0;
        ce_lua_timer_isr(&RT);
    }
    while (PT_period != 0u && (p_u32)(M.now - PT_next) <= 0x7FFFFFFFUL) {
        PT_next += PT_period;
        ce_lua_timer_isr(&RT);
    }
}

/* polls of a many-slice onTick; the longest poll in us */
static p_u32 slice_run(int use_alarm, p_u32 period, p_u32 phase)
{
    p_u32 now = 1000000UL, worst = 0u, len;
    int polls;

    setup();
    ce_lua_use_timer(&RT, 1);
    if (!use_alarm)
        RT.host.alarm = NULL;
    M.isr = timer_model;
    M.cost = 20;
    PT_period = period;
    PT_next = now + phase;
    CFG.job_limit_us = 100000;
    CFG.script = "function onTick() for i = 1, 8 do for j = 1, 30 do getSensor('Rpm') end end end";
    M.now = now;
    ce_lua_poll(&RT, now);                          /* the start; the first tick begins */
    for (polls = 0; polls < 60 && RT.env.invocations == 0; polls++) {
        M.now += 1000;
        timer_model();
        now = M.now;
        ce_lua_poll(&RT, now);
        len = M.now - now;
        if (len > worst)
            worst = len;
    }
    EQ(RT.env.invocations, 1);
    EQ(M.nwarn, 0);
    M.isr = NULL;
    PT_period = 0u;
    ce_lua_stop(&RT);
    return worst;
}

static void test_slice_timer(void)
{
    static const p_u32 phase[4] = { 0u, 300u, 700u, 999u };
    int i;
    p_u32 w;

    for (i = 0; i < 4; i++) {
        /* with the alarm: no later than the limit (400 us) and one getSensor() (20 us) */
        w = slice_run(1, 1000u, phase[i]);
        CHECK(w >= 400u);
        CHECK(w <= 400u + 2u * 20u);
        t_mix_u32(w);
        /* without it (a periodic interrupt only): within one period more */
        w = slice_run(0, 1000u, phase[i]);
        CHECK(w <= 400u + 1000u + 2u * 20u);
        /* a 10 ms period (SysTick on the HSI), alarm still exact */
        w = slice_run(1, 10000u, phase[i] * 10u);
        CHECK(w <= 400u + 2u * 20u);
    }
}

/* 80 ms of CAN frames (fpm per ms) whose callback calls getSensor() ngs times at 100 us
   (below, at and well above one 400 us slice); the 10 ms onTick must still run about every
   10 ms. timer = the firmware configuration (count hook only armed by the interrupt, the
   one-shot alarm, a 1 ms periodic interrupt). Returns the onTick count. */
static unsigned starve_run(int timer, int ngs, int fpm)
{
    ce_lua_frame f;
    static char script[256];
    p_u32 now = 1000000UL;
    int i, k;
    unsigned n;

    setup();
    if (timer) {
        ce_lua_use_timer(&RT, 1);
        M.isr = timer_model;
        PT_period = 1000u;
        PT_next = now + 300u;
    }
    M.cost = 100;
    sprintf(script, "n = 0 canRxAdd(0x100, function() for j = 1, %d do getSensor('Rpm') end n = n + 1 end) "
                    "setTickRate(100) function onTick() end", ngs);
    CFG.script = script;
    M.now = now;
    ce_lua_poll(&RT, now);
    EQ(RT.env.invocations, 1);
    for (i = 0; i < 80; i++) {
        for (k = 0; k < fpm; k++) {
            memset(&f, 0, sizeof f);
            f.id = 0x100u;
            f.len = 1;
            ce_lua_can_rx(&RT, 0, &f);
        }
        M.now += 1000;
        if (timer)
            timer_model();
        now = M.now;
        ce_lua_poll(&RT, now);
    }
    n = (unsigned)RT.env.invocations;
    EQ(M.nwarn, 0);
    M.isr = NULL;
    PT_period = 0u;
    ce_lua_stop(&RT);
    return n;
}

static void test_can_starve(void)
{
    static const int ngs[3] = { 2, 4, 12 };
    int t, g, r;
    unsigned n;

    for (t = 0; t < 2; t++)
        for (g = 0; g < 3; g++)
            for (r = 1; r <= 2; r++) {
                n = starve_run(t, ngs[g], r);
                CHECK(n >= 7u);                     /* 80 ms: one tick per 10 ms, at most one period late */
                t_mix_u32(n);
            }
}

/* ---- the memory plan (docs/TUNE_LAYOUT.md): the F405's two-region heap and its stack ----
   A dense rusEFI-style script of 8000 bytes or more must start in the heap the firmware is
   guaranteed (CE_LUA_HEAP_MIN = 55296 bytes, SRAM region first, CCM region second); on the
   Cortex-M4 (where the object sizes are the firmware's) the check is made, and the stack the
   start and the nesting limit use is painted and measured: at most 10240 bytes (the reserve is
   12288: the worst measured at LUAI_MAXCCALLS 32 is 8380, the main loop and the interrupts the
   rest). On the host the objects are larger (64-bit pointers), so only "no crash, a clean error"
   is checked. The probe script follows tools in the RAM plan (judge/ls/stack.c). */
#define PROBE_HEAP_MIN 55296u
/* the firmware's regions as the budget link prints them: region 1 is the CCM leftover (6352 on proteus-f4, the
   smaller of the two boards; 6568 on miata-ecus), region 0 the
   rest of 55296 (build.sh, docs/TUNE_LAYOUT.md) */
#define PROBE_R1 6352u
#define PROBE_R0 (PROBE_HEAP_MIN - PROBE_R1)
static union { double d; unsigned char b[PROBE_HEAP_MIN]; } probe_mem;
static char probe_buf[12 * 1024];

static const char *probe_dense(size_t target)
{
    size_t n = 0;
    int i = 0;

    n += (size_t)sprintf(probe_buf + n, "local t = Timer.new()\nlocal data = {0,0,0,0,0,0,0,0}\nsetTickRate(100)\n");
    while (n < target - 260u) {
        n += (size_t)sprintf(probe_buf + n,
            "local tab%d = {10, 20, 30, 40, 50, 60, 70, 80}\n"
            "function handler%d(bus, id, dlc, d)\n"
            "  local v = getBitRange(d, 8, 16) * 0.1 + tab%d[1]\n"
            "  if v > 100 then data[1] = v else data[2] = v - 1 end\n"
            "  return v\nend\n", i, i, i);
        i++;
    }
    n += (size_t)sprintf(probe_buf + n, "function onTick()\n  local x = getSensor('CLT') or 0\n  data[3] = x\nend\n");
    /* pad with a comment to the page's 8191 bytes: the largest script it holds */
    if (target >= 8191u && n + 3u <= 8191u) {
        n += (size_t)sprintf(probe_buf + n, "--");
        memset(probe_buf + n, 'x', 8191u - n);
        n = 8191u;
        probe_buf[n] = '\0';
    }
    return probe_buf;
}

/* getOutput() at the bottom of d nested calls: the hook keeps a whole output-channel block on the
   stack (ce_lua_eng_output). A script has no pcall, metatable or coroutine, so its own calls take no
   C stack and the hook is always as near the top. */
static const char *probe_output_deep(int d)
{
    (void)sprintf(probe_buf,
                  "setTickRate(100)\nfunction f(n)\n  if n <= 0 then return getOutput('rpm') or 0 end\n"
                  "  local v = f(n - 1)\n  return v\nend\nfunction onTick() f(%d) end\n", d);
    return probe_buf;
}

static int probe_out_calls;
static int probe_output(void *ctx, const char *name, float *v)
{
    (void)ctx;
    probe_out_calls++;
    return ce_lua_eng_output(&EENG, name, v);
}

static const char *probe_nested_fn(int d)
{
    int i;
    size_t n = 0;

    n += (size_t)sprintf(probe_buf + n, "local x = 1\n");
    for (i = 0; i < d; i++)
        n += (size_t)sprintf(probe_buf + n, "local function f%d() ", i);
    n += (size_t)sprintf(probe_buf + n, "x = 2 ");
    for (i = 0; i < d; i++)
        n += (size_t)sprintf(probe_buf + n, "end ");
    n += (size_t)sprintf(probe_buf + n, "\nfunction onTick() end\n");
    return probe_buf;
}

#define PROBE_PAINT 0xA5A5A5A5UL
#define PROBE_SPAN (24u * 1024u)

static void probe_sp(unsigned long *out)
{
    volatile unsigned long x = 0;

    *out = (unsigned long)&x;
}

/* the lowest word below `top` that is no longer the paint: the bytes of stack used */
static unsigned long probe_used(unsigned long top)
{
    volatile unsigned long *p = (volatile unsigned long *)((top - 600u - PROBE_SPAN) & ~3ul);
    unsigned i;

    for (i = 0; i < PROBE_SPAN / 4u; i++)
        if (p[i] != PROBE_PAINT)
            break;
    return top - (unsigned long)&p[i];
}

/* start `script` on the two-region heap; the stack used (0 on the host); *ok is the start's result */
static unsigned long probe_run(const char *script, int *ok)
{
    static ce_lua r;
    ce_lua_region reg[2];
    ce_lua_host h;
    unsigned long top = 0;
    unsigned long used = 0;

    probe_sp(&top);
    memset(&h, 0, sizeof h);
    h.ctx = &M;
    h.now_us = k_now;
    h.print = k_print;
    h.warning = k_warn;
    h.output = probe_output;
    reg[0].p = probe_mem.b;
    reg[0].n = PROBE_R0;
    reg[1].p = probe_mem.b + PROBE_R0;
    reg[1].n = sizeof probe_mem.b - PROBE_R0;
    ce_cfg_defaults(&TCFG);
    ce_lua_init(&r, reg, 2, &h, &TCFG);
#if defined(__arm__)
    {
        volatile unsigned long *p = (volatile unsigned long *)((top - 600u - PROBE_SPAN) & ~3ul);
        unsigned i;

        for (i = 0; i < PROBE_SPAN / 4u; i++)
            p[i] = PROBE_PAINT;
    }
#endif
    *ok = ce_lua_start(&r, script);
    ce_lua_poll(&r, 0);
    ce_lua_poll(&r, 20000);
#if defined(__arm__)
    used = probe_used(top);
#else
    (void)probe_used;
    (void)top;
#endif
    ce_lua_stop(&r);
    return used;
}

static void test_memory_plan(void)
{
    int ok = 0, d;
    unsigned long used;
    size_t len;

    setup();
    /* the reference dense script: the page's 8191 bytes */
    len = strlen(probe_dense(8191u));
    EQ((long)len, 8191L);
    used = probe_run(probe_buf, &ok);
#if defined(__arm__)
    CHECK(sizeof(void *) == 4u);
    CHECK(ok);                                 /* starts in CE_LUA_HEAP_MIN, SRAM region then CCM region */
    CHECK(used <= 10240u);
#else
    (void)used;
    (void)ok;
#endif
    /* the nesting limit: a script nested a few levels loads; one nested far past LUAI_MAXCCALLS (32)
       gives a clean error, on the same stack */
    used = probe_run(probe_nested_fn(8), &ok);
    CHECK(ok);
#if defined(__arm__)
    CHECK(used <= 10240u);
#endif
    /* depth 28 is the deepest that loads (8372 bytes of stack on the M4), 30 is the one that fails
       using the most stack (8900): both in the reserve */
    used = probe_run(probe_nested_fn(28), &ok);
#if defined(__arm__)
    CHECK(ok);
    CHECK(used <= 10240u);
#else
    (void)used;
#endif
    used = probe_run(probe_nested_fn(30), &ok);
#if defined(__arm__)
    CHECK(!ok);
    CHECK(used <= 10240u);
#endif
    for (d = 48; d <= 120; d += 72) {
        used = probe_run(probe_nested_fn(d), &ok);
        CHECK(!ok);                            /* "too many C levels", not a crash */
#if defined(__arm__)
        CHECK(used <= 10240u);
#endif
    }
    /* a script that reads an output channel, from the top and from 40 calls down: the same stack */
    {
        unsigned long near_top;

        ce_cfg_defaults(&ECFG);
        ce_engine_init(&EENG, &ECFG);
        probe_out_calls = 0;
        near_top = probe_run(probe_output_deep(0), &ok);
        CHECK(ok);
        CHECK(probe_out_calls > 0);
        probe_out_calls = 0;
        used = probe_run(probe_output_deep(40), &ok);
        CHECK(ok);
        CHECK(probe_out_calls > 0);
#if defined(__arm__)
        printf("lua stack: getOutput %lu bytes, under 40 calls %lu\n", near_top, used);
        CHECK(used <= near_top + 64u);
        CHECK(used <= 4096u + CE_OCH_SIZE);     /* far from the parser's worst above */
#else
        (void)near_top;
#endif
    }
    /* first fit goes to region 0, and a block too big for either region is refused, not split */
    {
        ce_lua_heap hp;
        ce_lua_region reg[2];
        void *a, *b;

        reg[0].p = probe_mem.b;
        reg[0].n = 4096u;
        reg[1].p = probe_mem.b + 4096u;
        reg[1].n = 2048u;
        ce_lua_heap_init_regions(&hp, reg, 2);
        EQ((long)ce_lua_heap_size(&hp), 6144L);
        a = ce_lua_heap_alloc(&hp, NULL, 0, 3000u);
        b = ce_lua_heap_alloc(&hp, NULL, 0, 1500u);      /* does not fit what is left of region 0 */
        CHECK(a != NULL && b != NULL);
        CHECK((unsigned char *)a >= probe_mem.b && (unsigned char *)a < probe_mem.b + 4096u);
        CHECK((unsigned char *)b >= probe_mem.b + 4096u && (unsigned char *)b < probe_mem.b + 6144u);
        CHECK(ce_lua_heap_alloc(&hp, NULL, 0, 4500u) == NULL);   /* larger than either region */
        EQ((long)hp.denied, 1L);
        (void)ce_lua_heap_alloc(&hp, a, 3000u, 0u);
        (void)ce_lua_heap_alloc(&hp, b, 1500u, 0u);
        EQ((long)ce_lua_heap_used(&hp), 0L);
        /* after both are freed a block of nearly a whole region fits again */
        a = ce_lua_heap_alloc(&hp, NULL, 0, 4000u);
        CHECK(a != NULL && (unsigned char *)a < probe_mem.b + 4096u);
        (void)ce_lua_heap_alloc(&hp, a, 4000u, 0u);
    }
}

/* the script from a reader (the flash record, zero copy): rewound at each start, the same chunk */
static const char *rd_text;
static int rd_pos, rd_rewinds;

static const char *rd_piece(void *ud, size_t *n)
{
    size_t len = strlen(rd_text);

    (void)ud;
    if (n == NULL) {                           /* rewind */
        rd_pos = 0;
        rd_rewinds++;
        return NULL;
    }
    if ((size_t)rd_pos >= len) {
        *n = 0;
        return NULL;
    }
    *n = len - (size_t)rd_pos > 7u ? 7u : len - (size_t)rd_pos;      /* pieces of 7 bytes */
    rd_pos += (int)*n;
    return rd_text + rd_pos - (int)*n;
}

static void test_reader(void)
{
    float v = 0.0f;

    setup();
    rd_text = "function onTick() end\nfunction testFunc() return 41 + 1 end\n";
    rd_rewinds = 0;
    CHECK(ce_lua_start_reader(&RT, rd_piece, NULL) == 1);
    EQ(rd_rewinds, 1);
    CHECK(ce_lua_start_reader(&RT, rd_piece, NULL) == 1);        /* a second start reads it again */
    EQ(rd_rewinds, 2);
    ce_lua_stop(&RT);
    /* a syntax error in a later piece is a failed start */
    rd_text = "function onTick() end\nfunction ( bad\n";
    CHECK(ce_lua_start_reader(&RT, rd_piece, NULL) == 0);
    CHECK(RT.failed);
    /* ce_lua_poll starts the script of the options when none is running */
    setup();
    rd_text = "n = 0 function onTick() n = n + 1 end\n";
    RT.opt.reader = rd_piece;
    ce_lua_poll(&RT, 1000);
    EQ(RT.started, 1);
    (void)v;
}


void test_lua(void)
{
    test_basic();
    test_strtof();
    test_random();
    test_heap();
    test_oom();
    test_hooks();
    test_classes();
    test_can_filter();
    test_runtime();
    test_lib();
    test_engine_glue();
    test_apply();
    test_engine_safety();
    test_fmt();
    test_time_limit();
    test_defaults();
    test_resumable();
    test_slice_timer();
    test_can_starve();
    test_reseed_and_misc();
    test_table3d();
    test_rf_classes();
    test_rf_basic();
    test_rf_msb();
    test_memory_plan();
    test_reader();
}

#endif

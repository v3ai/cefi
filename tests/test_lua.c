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

#ifndef CE_LUA

void test_lua(void)
{
}

#else

#include "ce_lua_eng.h"
#include "ce_lua_int.h"
#include "ce_lua_lib.h"
#include "ce_fmath.h"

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
} mk;

static mk M;

static union {
    double align;
    unsigned char b[48 * 1024];
} HEAP;

static ce_lua RT;
static ce_lua_cfg CFG;

static p_u32 k_now(void *c)
{
    return ((mk *)c)->now;
}

static int k_sensor(void *c, int idx, float *v)
{
    mk *m = (mk *)c;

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
    h.print = k_print;
    h.warning = k_warn;
    h.can_tx = k_tx;
    M.cal = 550.0f;
    ce_lua_cfg_defaults(&CFG);
    ce_lua_init(&RT, HEAP.b, sizeof HEAP.b, &h, &CFG);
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
static void test_oom(void)
{
    static union { double d; unsigned char b[40 * 1024]; } mem;
    ce_lua r;
    ce_lua_cfg c;
    ce_lua_host h;
    size_t sz;
    int ok_seen = 0, fail_seen = 0, ok_after_fail = 0;

    memset(&h, 0, sizeof h);
    h.ctx = &M;
    h.now_us = k_now;
    h.warning = k_warn;
    h.print = k_print;
    ce_lua_cfg_defaults(&c);
    c.script = "x = {1, 2, 3, 4, 5, 6, 7, 8}\nfunction onTick() x[1] = x[1] + 1 end\n";
    M.nwarn = 0;
    for (sz = 0; sz <= sizeof mem.b; sz += 1024) {
        ce_lua_init(&r, mem.b, sz, &h, &c);
        if (ce_lua_start(&r, c.script)) {
            ok_seen = 1;
            if (fail_seen)
                ok_after_fail = 1;
            ce_lua_poll(&r, 0);
            ce_lua_poll(&r, 10000);
        } else {
            fail_seen = 1;
            CHECK(r.failed);
        }
        ce_lua_stop(&r);
        EQ(ce_lua_heap_used(&r.heap), 0);
    }
    CHECK(ok_seen && fail_seen && ok_after_fail);
    CHECK(M.nwarn > 0);                               /* C6730 */
    /* size 0: lua_newstate gets nothing */
    ce_lua_init(&r, mem.b, 0, &h, &c);
    CHECK(!ce_lua_start(&r, c.script));
    /* the script that allocates without end ends in an error, not in a crash */
    ce_lua_init(&r, mem.b, 32u * 1024u, &h, &c);
    CHECK(!ce_lua_start(&r, "t = {} for i = 1, 100000 do t[i] = {i} end"));
    EQ(ce_lua_heap_used(&r.heap), 0);
    CHECK(strstr(M.last_warn, "memory") != NULL);
    ce_lua_init(&r, mem.b, 32u * 1024u, &h, &c);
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
    strcpy(CFG.vin, "GM123");
    EQ(run_milli("function testFunc() return vin(0) end"), 0x47L * 1000L);
    EQ(run_milli("function testFunc() return vin(1) end"), 0x4DL * 1000L);
    EQ(run_milli("function testFunc() return vin(17) == nil and 1 or 0 end"), 1000);
    /* TestGetCalibration, TestSetCalibration */
    EQ(run_milli("function testFunc() return getCalibration(\"cranking.rpm\") end"), 550000L);
    EQ(run_milli("function testFunc() setCalibration(\"cranking.rpm\", 900, false) return getCalibration(\"cranking.rpm\") end"), 900000L);
    EQ(run_milli("function testFunc() return getCalibration(\"no.such\") == nil and 1 or 0 end"), 1000);
    /* TestGetSensorByIndex: index 10 invalid then 33 */
    M.sok[10] = 0;
    CHECK(num("function testFunc() return getSensorByIndex(10) end", &v) == 4);   /* nil: not a number */
    M.sok[10] = 1;
    M.sv[10] = 33.0f;
    EQ(run_milli("function testFunc() return getSensorByIndex(10) end"), 33000L);
    /* TestGetSensorByName ("CLT" is index 1) */
    M.sok[1] = 0;
    CHECK(num("function testFunc() return getSensor(\"CLT\") end", &v) == 4);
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
            CFG.table[1].val[i] = 33.0f;
        EQ(run_milli("function testFunc() return table3d(2, 1000, 40) end"), 33000L);
        for (i = 0; i < 64; i++)
            CFG.table[1].val[i] = 14.0f;
        EQ(run_milli("function testFunc() return table3d(2, 1000, 40) end"), 14000L);
    }
    /* TestCurve: a curve named "hello", 500..570 over 0..70 */
    {
        int i;

        strcpy(CFG.curve_name[3], "hello");
        for (i = 0; i < 8; i++) {
            CFG.curve[3].bins[i] = (float)(10 * i);
            CFG.curve[3].val[i] = (float)(500 + 10 * i);
        }
        EQ(ce_lua_find_curve(&CFG, "helLO"), 3);
        EQ(run_milli("function testFunc() index = findCurveIndex(\"HELLO\") return curve(index, 40) end"), 540000L);
        /* outside the bins: the end values */
        EQ(run_milli("function testFunc() return curve(4, -5) end"), 500000L);
        EQ(run_milli("function testFunc() return curve(4, 500) end"), 570000L);
        CHECK(num("function testFunc() return findCurveIndex(\"none\") end", &v) == 4);
    }
    /* findSetting and findTableIndex */
    strcpy(CFG.setting_name[2], "gain");
    CFG.setting[2] = 7.5f;
    strcpy(CFG.table_name[1], "tbl");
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
            EQ(ce_lua_can_add_filter(r, i, 0, CE_LUA_ANY_BUS, -1), 1);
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
    CHECK(strstr(M.last_print, "returned number: 0.3333333") != NULL);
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
    CHECK(CFG.can_rx_workaround);
    f.id = 7;
    f.len = 1;
    ce_lua_can_rx(&RT, 0, &f);
    ce_lua_poll(&RT, 1);
    EQ(milli(RT.env.fuel_add), 5000L);
    ce_lua_stop(&RT);
    CFG.can_rx_workaround = 0;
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

static void test_engine_glue(void)
{
    ce_can_frame cf, out[4];
    float v = 0.0f;
    p_u32 fuel0, seq0;
    p_s32 adv0;

    ce_cfg_defaults(&ECFG);
    ce_engine_init(&EENG, &ECFG);
    ce_lua_eng_init(&GL, &EENG, &ECFG, GHEAP.b, sizeof GHEAP.b);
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
    CHECK(egl_run("function testFunc() return getSensor('Lambda1') end", &v) == 4);     /* no reading: nil */
    EENG.status |= CE_ST_CLT_FAIL;
    CHECK(egl_run("function testFunc() return getSensor('CLT') end", &v) == 4);
    EENG.status = (p_u32)(EENG.status & ~CE_ST_CLT_FAIL);
    EQ(egl_milli("function testFunc() return getEngineState() end"), 2000L);
    /* getOutput() reads the output channel by name */
    EQ(egl_milli("function testFunc() return getOutput('rpm') end"), 2500000L);
    EQ(egl_milli("function testFunc() return getOutput('clt') end"), 85300L);
    EQ(egl_milli("function testFunc() return getOutput('vbat') end"), 13800L);
    CHECK(egl_run("function testFunc() return getOutput('nope') end", &v) == 4);
    /* a script's own sensor wins, and times out after 100 ms */
    EQ(egl_milli("function testFunc() local s = Sensor.new('Tps2') s:set(0.95) return getSensor('Tps2') end"), 950L);
    CHECK(egl_run("function testFunc() return getSensor('Tps2') end", &v) == 4);       /* gone with the VM */
    /* calibration by the tune's field names */
    EQ(egl_milli("function testFunc() return getCalibration('cylinders') end"), 4000L);
    EQ(egl_milli("function testFunc() setCalibration('cylinders', 6, true) return getCalibration('cylinders') end"), 6000L);
    EQ(ECFG.cylinders, 6);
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
    /* a frame in: a script reads it */
    GL.lcfg.script = "canRxAdd(0x321, function(bus, id, dlc, data) setFuelAdd(data[1]) end)";
    ce_lua_eng_poll(&GL, 1000, 1);
    memset(&cf, 0, sizeof cf);
    cf.id = 0x321;
    cf.len = 1;
    cf.d[0] = 9;
    ce_lua_eng_can_rx(&GL, 0, &cf);
    ce_lua_eng_poll(&GL, 2000, 2);
    EQ(milli(GL.rt.env.fuel_add), 9000L);
    /* what a script sets is applied to the targets of the pass */
    GL.lcfg.script = "function onTick() setFuelMult(1.5) setTimingAdd(2) setTimingMult(0.5) setIgnDisabled(true) end";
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
    GL.lcfg.script = "function onTick() setFuelAdd(0.01) end";
    ce_lua_reset(&GL.rt);
    ce_lua_eng_poll(&GL, 4000, 4);
    EENG.next.fuel_us = 4000UL;
    EENG.next.seq_us = 4000UL;
    EENG.next.batch_us = 2000UL;
    ce_lua_eng_apply(&GL);
    CHECK(EENG.next.fuel_us > 4000UL);
    t_mix_u32((p_u32)EENG.next.fuel_us);
    /* a script that sets nothing changes nothing, to the last microsecond */
    GL.lcfg.script = "function onTick() end";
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
}

#endif

/* test_gpio.c - the smart GPIO chip framework, external PWM, protected GPIO, the pin
 * repository and OutputPin. Translated from rusEFI unit_tests/tests/test_gpiochip.cpp
 * (gpioext.testGpioExt), test_hardware_pwm.cpp (the external PWM tests) and
 * test_gpio.cpp (gpio.testPinInit*, multipleInit, deInit, issue10311_*, pinSet*) at
 * 4185dc5, with rusEFI's numbers; the cases it adds are marked "cefi".
 * The issue10311_* tests of rusEFI assert behaviour its own comments call bugs (a failed
 * claim writes the pin and later releases the real owner); cefi's expectations are the
 * behaviour those comments ask for, and are marked. */
#include <string.h>
#include "t.h"
#include "ce_gpio.h"
#include "ce_pinrepo.h"
#include "ce_smartgpio.h"

/* A6 and B5 as brain pins */
#define PIN_A6 (CE_PIN_ONCHIP_FIRST + 6)
#define PIN_B5 (CE_PIN_ONCHIP_FIRST + 16 + 5)
#define BASE0  (CE_PIN_ONCHIP_LAST + 1)

static int io_state;
static int initcalls;
static int calls_to_failed_chip;

static int good_init(void *ctx)
{
    (void)ctx;
    initcalls++;
    return 0;
}

static int chip1_read(void *ctx, unsigned pin)
{
    (void)ctx;
    return (pin & 1u) ? 1 : 0;
}

static int chip2_write(void *ctx, unsigned pin, int value)
{
    (void)ctx;
    (void)pin;
    /* rusEFI's chip, as is: it uses the value as the bit number */
    if (value) {
        io_state |= (1 << value);
    } else {
        io_state &= ~(1 << value);
    }
    return 0;
}

static int chip3_write(void *ctx, unsigned pin, int value)
{
    (void)ctx;
    (void)pin;
    (void)value;
    calls_to_failed_chip++;
    return 0;
}

static int chip3_init(void *ctx)
{
    (void)ctx;
    return -1;
}

static void chip_zero(ce_gpio_chip *c)
{
    c->ctx = 0;
    c->init = 0;
    c->set_pad_mode = 0;
    c->write_pad = 0;
    c->read_pad = 0;
    c->set_pad_pwm = 0;
    c->get_diag = 0;
    c->deinit = 0;
    c->debug = 0;
    c->need_init = 0;
    c->init_cnt = 0;
    c->alive_cnt = 0;
    c->status_code = 0;
}

static void test_gpioext(void)
{
    ce_gpio_hub hub;
    ce_gpio_chip c1, c2, c3;
    int base1, base2, base3, ret;

    ce_gpio_hub_init(&hub);
    io_state = 0;
    initcalls = 0;
    calls_to_failed_chip = 0;
    chip_zero(&c1);
    chip_zero(&c2);
    chip_zero(&c3);
    c1.init = good_init;
    c1.read_pad = chip1_read;
    c2.init = good_init;
    c2.write_pad = chip2_write;
    c3.init = chip3_init;
    c3.write_pad = chip3_write;

    /* should fail to register chip with zero gpios */
    CHECK(!(ce_gpio_register(&hub, BASE0, "invalid", &c1, 0) > 0));
    /* should fail to register chip with base overlapping on-chip gpios */
    CHECK(!(ce_gpio_register(&hub, CE_PIN_ONCHIP_LAST - 1, "invalid", &c1, 0) > 0));
    EQ(ce_gpio_register(&hub, CE_PIN_ONCHIP_LAST - 1, "invalid", &c1, 4), -101);

    base1 = ce_gpio_register(&hub, BASE0, "input only", &c1, 16);
    CHECK(base1 > 0);
    EQ(ce_gpio_total_pins(&hub), 16);

    /* should fail to register chip overlapping other one */
    CHECK(!(ce_gpio_register(&hub, BASE0 + 15, "output only", &c2, 16) > 0));
    base2 = ce_gpio_register(&hub, BASE0 + 16, "output only", &c2, 16);
    CHECK(base2 > 0);
    /* this chip will fail to init, but should be registered without errors */
    base3 = ce_gpio_register(&hub, BASE0 + 16 + 16, "failed chip", &c3, 16);
    CHECK(base3 > 0);
    EQ(ce_gpio_total_pins(&hub), 48);

    /* init 3 chips, one will fail */
    ret = ce_gpio_init_all(&hub);
    EQ(ret, 32);
    /* two drivers should be inited */
    EQ(initcalls, 2);

    /* gpio reads */
    CHECK(ce_gpio_read_pad(&hub, (p_u16)(base1 + 0)) == 0);
    CHECK(ce_gpio_read_pad(&hub, (p_u16)(base1 + 1)) != 0);

    /* gpio write */
    (void)ce_gpio_write_pad(&hub, (p_u16)(base2 + 0), 0);
    (void)ce_gpio_write_pad(&hub, (p_u16)(base2 + 1), 1);
    EQ(io_state, 0x02);

    /* try to access the failed chip: rusEFI's criticalError throws */
    EQ(hub.err.count, 0);
    EQ(ce_gpio_write_pad(&hub, (p_u16)(base3 + 0), 0), -108);
    EQ(ce_gpio_write_pad(&hub, (p_u16)(base3 + 1), 1), -108);
    EQ(hub.err.count, 2);
    EQ(hub.err.last_code, CE_ERR_GPIOCHIP_NOT_FOUND);
    EQ(calls_to_failed_chip, 0);

    /* read/write outside range */
    CHECK(ce_gpio_read_pad(&hub, (p_u16)(base1 - 1)) < 0);
    EQ(ce_gpio_write_pad(&hub, (p_u16)(base1 - 1), 1), -108);
    CHECK(ce_gpio_read_pad(&hub, (p_u16)(base3 + 16)) < 0);
    EQ(ce_gpio_write_pad(&hub, (p_u16)(base3 + 16), 1), -108);
    EQ(hub.err.count, 4);

    /* cefi: unsupported operations of a chip answer like rusEFI's default methods */
    EQ(ce_gpio_write_pad(&hub, (p_u16)(base1 + 0), 1), -1);     /* input only chip */
    EQ(ce_gpio_read_pad(&hub, (p_u16)(base2 + 0)), -1);         /* output only chip */
    EQ(ce_gpio_set_pad_mode(&hub, (p_u16)base1, CE_PAD_INPUT), -1);
    EQ(ce_gpio_set_pad_mode(&hub, 5, CE_PAD_INPUT), -107);
    EQ(ce_gpio_get_diag(&hub, (p_u16)base1), CE_DIAG_OK);
    EQ(ce_gpio_get_diag(&hub, 5), CE_DIAG_UNKNOWN);
    EQ(ce_gpio_pin_offset(&hub, (p_u16)(base2 + 3)), 3);
    EQ(ce_gpio_pin_offset(&hub, 5), -1);
    CHECK(ce_gpio_chip_name(&hub, (p_u16)(base2 + 3)) != 0);
    CHECK(ce_gpio_chip_name(&hub, 5) == 0);

    /* cefi: unregister, base only */
    EQ(ce_gpio_unregister(&hub, (p_u16)(base2 + 1)), -106);
    EQ(ce_gpio_unregister(&hub, 5), -105);
    EQ(ce_gpio_unregister(&hub, (p_u16)base2), 0);
    EQ(ce_gpio_total_pins(&hub), 16 + 0);       /* chip 3 was dropped by init, chip 2 gone */
}

static void test_register_errors(void)
{
    ce_gpio_hub hub;
    ce_gpio_chip c;
    int i;

    ce_gpio_hub_init(&hub);
    chip_zero(&c);
    c.init = good_init;

    /* cefi: beyond the last pin */
    EQ(ce_gpio_register(&hub, CE_PIN_LAST, "x", &c, 2), -101);
    CHECK(ce_gpio_register(&hub, CE_PIN_LAST, "x", &c, 1) > 0);
    /* cefi: the exact interval test. rusEFI misses a new chip enclosing an old one
     * (its in_range checks both ends strictly inside), here it is -103 */
    EQ(ce_gpio_register(&hub, CE_PIN_LAST - 3, "enclose", &c, 8), -101);
    EQ(ce_gpio_register(&hub, CE_PIN_LAST - 3, "enclose", &c, 4), -103);
    EQ(ce_gpio_register(&hub, CE_PIN_LAST, "same", &c, 1), -102);
    EQ(ce_gpio_unregister(&hub, CE_PIN_LAST), 0);
    CHECK(ce_gpio_register(&hub, 200 + 10, "mid", &c, 4) > 0);
    EQ(ce_gpio_register(&hub, 200 + 5, "encloses mid", &c, 20), -103);
    EQ(ce_gpio_register(&hub, 200 + 8, "ends inside", &c, 4), -103);
    EQ(ce_gpio_register(&hub, 200 + 12, "starts inside", &c, 8), -102);
    /* next to each other is fine */
    CHECK(ce_gpio_register(&hub, 200 + 14, "after", &c, 4) > 0);
    CHECK(ce_gpio_register(&hub, 200 + 6, "before", &c, 4) > 0);

    /* cefi: -104 when no slot is left */
    ce_gpio_hub_init(&hub);
    for (i = 0; i < CE_GPIO_MAX_CHIPS; i++) {
        CHECK(ce_gpio_register(&hub, (p_u16)(BASE0 + i * 2), "c", &c, 2) > 0);
    }
    EQ(ce_gpio_register(&hub, (p_u16)(BASE0 + 100), "one too many", &c, 2), -104);
}

/* ---- external PWM (test_hardware_pwm.cpp) ---- */

typedef struct rec_pwm {
    float last_f, last_d;
    int calls, bad_pin;
    float max_f;                /* LimitedPwmChip: refuse a frequency above this (0: no limit) */
} rec_pwm;

static int rec_init(void *ctx)
{
    (void)ctx;
    return 0;
}

static int rec_pwm_fn(void *ctx, unsigned pin, float f, float d)
{
    rec_pwm *r = (rec_pwm *)ctx;

    if (pin != 0) {
        r->bad_pin++;
    }
    if (r->max_f > 0.0f && f > r->max_f) {
        return -1;
    }
    r->last_f = f;
    r->last_d = d;
    r->calls++;
    return 0;
}

static int feq(float a, float b)
{
    float d = a - b;
    return d < 0.00001f && d > -0.00001f;
}

static void test_ext_pwm(void)
{
    ce_gpio_hub hub;
    ce_gpio_chip chip;
    rec_pwm r;
    ce_gpio_pwm *pwm;

    /* ExternalFrequencyUpdateKeepsInitialFrequency */
    ce_gpio_hub_init(&hub);
    chip_zero(&chip);
    chip.ctx = &r;
    chip.init = rec_init;
    chip.set_pad_pwm = rec_pwm_fn;
    r.last_f = 0.0f; r.last_d = 0.0f; r.calls = 0; r.bad_pin = 0; r.max_f = 0.0f;
    EQ(ce_gpio_register(&hub, CE_PIN_HBRIDGE_1_OUT, "H-bridge", &chip, 1), CE_PIN_HBRIDGE_1_OUT);
    EQ(ce_gpio_init_all(&hub), 1);
    pwm = ce_gpio_try_init_pwm(&hub, "lua", CE_PIN_HBRIDGE_1_OUT, 100.0f, 0.5f);
    CHECK(pwm != 0);
    CHECK(feq(r.last_f, 100.0f));
    CHECK(feq(r.last_d, 0.5f));
    /* SimplePwm::setFrequency delegates here for a hardware-backed Lua output;
     * PR #10217: the wrapper previously rejected this update */
    CHECK(ce_gpio_pwm_set_frequency(pwm, 300.0f));
    CHECK(feq(r.last_f, 300.0f));
    /* updating duty must reuse the newly accepted frequency */
    ce_gpio_pwm_set_duty(pwm, 0.25f);
    CHECK(feq(r.last_d, 0.25f));
    CHECK(feq(r.last_f, 300.0f));
    EQ(r.bad_pin, 0);

    /* ExternalFrequencyChangePreservesDutyAndRejectedRequestState */
    ce_gpio_hub_init(&hub);
    r.last_f = 0.0f; r.last_d = 0.0f; r.calls = 0; r.max_f = 300.0f;
    EQ(ce_gpio_register(&hub, CE_PIN_HBRIDGE_1_OUT, "H-bridge", &chip, 1), CE_PIN_HBRIDGE_1_OUT);
    EQ(ce_gpio_init_all(&hub), 1);
    pwm = ce_gpio_try_init_pwm(&hub, "lua", CE_PIN_HBRIDGE_1_OUT, 100.0f, 0.5f);
    CHECK(pwm != 0);
    ce_gpio_pwm_set_duty(pwm, 0.75f);
    /* 300 Hz succeeds while preserving the most recently set duty */
    CHECK(ce_gpio_pwm_set_frequency(pwm, 300.0f));
    CHECK(feq(r.last_f, 300.0f));
    CHECK(feq(r.last_d, 0.75f));
    CHECK(!ce_gpio_pwm_set_frequency(pwm, 400.0f));
    /* a refused update must retain the last accepted frequency and duty */
    CHECK(feq(r.last_f, 300.0f));
    CHECK(feq(r.last_d, 0.75f));
    ce_gpio_pwm_set_duty(pwm, 0.25f);
    CHECK(feq(r.last_f, 300.0f));
    CHECK(feq(r.last_d, 0.25f));

    /* cefi: bad frequencies are refused without calling the chip */
    {
        int calls = r.calls;
        CHECK(!ce_gpio_pwm_set_frequency(pwm, 0.0f));
        CHECK(!ce_gpio_pwm_set_frequency(pwm, -5.0f));
        EQ(r.calls, calls);
    }

    /* cefi: a chip that cannot PWM gives NULL (software PWM fallback), no error */
    ce_gpio_hub_init(&hub);
    chip.set_pad_pwm = 0;
    EQ(ce_gpio_register(&hub, CE_PIN_HBRIDGE_1_OUT, "H-bridge", &chip, 1), CE_PIN_HBRIDGE_1_OUT);
    CHECK(ce_gpio_try_init_pwm(&hub, "lua", CE_PIN_HBRIDGE_1_OUT, 100.0f, 0.5f) == 0);
    EQ(hub.err.count, 0);
    CHECK(ce_gpio_try_init_pwm(&hub, "lua", 5, 100.0f, 0.5f) == 0);     /* no chip */
    EQ(hub.err.count, 0);

    /* cefi: running out of the 5 PWM devices is a critical error */
    ce_gpio_hub_init(&hub);
    chip.set_pad_pwm = rec_pwm_fn;
    r.max_f = 0.0f;
    {
        int i;
        ce_gpio_chip multi;
        chip_zero(&multi);
        multi.init = rec_init;
        multi.set_pad_pwm = 0;
        EQ(ce_gpio_register(&hub, BASE0, "five", &chip, 1), BASE0);
        for (i = 0; i < CE_GPIO_MAX_PWMS; i++) {
            CHECK(ce_gpio_try_init_pwm(&hub, "p", BASE0, 100.0f, 0.5f) != 0);
        }
        EQ(hub.err.count, 0);
        CHECK(ce_gpio_try_init_pwm(&hub, "p", BASE0, 100.0f, 0.5f) == 0);
        EQ(hub.err.last_code, CE_ERR_OUT_OF_PWM);
    }
}

/* ---- pin repository and OutputPin (test_gpio.cpp) ---- */

static void test_pinrepo(void)
{
    ce_pinrepo repo;
    ce_outpin dut, other;
    int a6 = PIN_A6 - CE_PIN_ONCHIP_FIRST;

    ce_pinrepo_init(&repo, 0, 0);
    ce_outpin_zero(&dut, &repo);
    ce_outpin_zero(&other, &repo);

    /* testPinInitNonInverted: the "hardware" pin is on initially, init turns it off */
    repo.mock[a6] = 1;
    CHECK(ce_pin_read(&repo, PIN_A6));
    EQ(ce_outpin_init(&dut, "test", PIN_A6, CE_OM_DEFAULT), 0);
    CHECK(!ce_pin_read(&repo, PIN_A6));
    ce_outpin_deinit(&dut);

    /* testPinInitInverted */
    repo.mock[a6] = 0;
    CHECK(!ce_pin_read(&repo, PIN_A6));
    EQ(ce_outpin_init(&dut, "test", PIN_A6, CE_OM_INVERTED), 0);
    CHECK(ce_pin_read(&repo, PIN_A6));
    ce_outpin_deinit(&dut);

    /* pinSetNotInverted */
    EQ(ce_outpin_init(&dut, "test", PIN_A6, CE_OM_DEFAULT), 0);
    CHECK(!ce_pin_read(&repo, PIN_A6));        /* initial state should be logic 0 */
    ce_outpin_set(&dut, 1);
    CHECK(ce_pin_read(&repo, PIN_A6));
    CHECK(ce_outpin_get(&dut));
    ce_outpin_set(&dut, 0);
    CHECK(!ce_pin_read(&repo, PIN_A6));
    CHECK(!ce_outpin_get(&dut));
    ce_outpin_deinit(&dut);

    /* pinSetInverted */
    EQ(ce_outpin_init(&dut, "test", PIN_A6, CE_OM_INVERTED), 0);
    CHECK(ce_pin_read(&repo, PIN_A6));
    ce_outpin_set(&dut, 1);
    CHECK(!ce_pin_read(&repo, PIN_A6));
    CHECK(ce_outpin_get(&dut));
    ce_outpin_set(&dut, 0);
    CHECK(ce_pin_read(&repo, PIN_A6));
    CHECK(!ce_outpin_get(&dut));
    ce_outpin_deinit(&dut);

    /* multipleInit: initial setup is ok, reinit with the same pin is ok, reinit with a
     * DIFFERENT pin fails */
    EQ(repo.err.count, 0);
    EQ(ce_outpin_init(&dut, "testPin", PIN_A6, CE_OM_DEFAULT), 0);
    EQ(ce_outpin_init(&dut, "testPin", PIN_A6, CE_OM_DEFAULT), 0);
    EQ(repo.err.count, 0);          /* (rusEFI with ownership on reports a duplicate: #10311) */
    EQ(ce_outpin_init(&dut, "testPin", PIN_B5, CE_OM_DEFAULT), -1);
    EQ(repo.err.count, 1);
    EQ(repo.err.last_code, CE_ERR_PIN_REASSIGN);

    /* deInit: reinit with a DIFFERENT pin works after deinit */
    ce_outpin_deinit(&dut);
    EQ(ce_outpin_init(&dut, "testPin", PIN_B5, CE_OM_DEFAULT), 0);
    CHECK(ce_pin_owner(&repo, PIN_A6) == 0);
    CHECK(ce_pin_owner(&repo, PIN_B5) != 0);
    ce_outpin_deinit(&dut);
    CHECK(ce_pin_owner(&repo, PIN_B5) == 0);
    EQ(repo.err.count, 1);
}

static void test_issue10311(void)
{
    ce_pinrepo repo;
    ce_outpin out, failed;
    int a6 = PIN_A6 - CE_PIN_ONCHIP_FIRST;

    /* duplicateInputInputClaimPreservesOriginalOwner (same as rusEFI) */
    ce_pinrepo_init(&repo, 0, 0);
    ce_pin_set_pad_mode(&repo, "issue10311 original input", PIN_A6, 0);
    EQ(repo.err.count, 0);
    ce_pin_set_pad_mode(&repo, "issue10311 duplicate input", PIN_A6, 0);
    EQ(repo.err.count, 1);
    EQ(repo.err.last_code, CE_ERR_PIN_USED);
    CHECK(ce_pin_owner(&repo, PIN_A6) != 0);
    CHECK(strcmp(ce_pin_owner(&repo, PIN_A6), "issue10311 original input") == 0);

    /* inputThenOutputDuplicateClaim: rusEFI's test records the bugs (the failed output
     * init still changes the input's level, remembers the pin, and its deInit removes the
     * input owner's registration); cefi keeps owner, level and registration. */
    ce_pinrepo_init(&repo, 0, 0);
    ce_outpin_zero(&failed, &repo);
    ce_pin_set_pad_mode(&repo, "issue10311 input owner", PIN_A6, 0);
    repo.mock[a6] = 1;
    CHECK(ce_pin_read(&repo, PIN_A6));
    EQ(ce_outpin_init(&failed, "issue10311 output claimant", PIN_A6, CE_OM_DEFAULT), -4);
    EQ(repo.err.count, 1);
    CHECK(strcmp(ce_pin_owner(&repo, PIN_A6), "issue10311 input owner") == 0);
    CHECK(ce_pin_read(&repo, PIN_A6));                      /* rusEFI: false */
    EQ(failed.pin, CE_PIN_UNASSIGNED);                      /* rusEFI: A6 */
    ce_outpin_deinit(&failed);
    CHECK(ce_pin_owner(&repo, PIN_A6) != 0);                /* rusEFI: nullptr */

    /* outputThenInputDuplicateClaimRetainsOwnerAndLevel (same as rusEFI) */
    ce_pinrepo_init(&repo, 0, 0);
    ce_outpin_zero(&out, &repo);
    EQ(ce_outpin_init(&out, "issue10311 output owner", PIN_A6, CE_OM_DEFAULT), 0);
    ce_outpin_set(&out, 1);
    CHECK(ce_pin_read(&repo, PIN_A6));
    ce_pin_set_pad_mode(&repo, "issue10311 input claimant", PIN_A6, 0);
    EQ(repo.err.count, 1);
    CHECK(strcmp(ce_pin_owner(&repo, PIN_A6), "issue10311 output owner") == 0);
    CHECK(ce_pin_read(&repo, PIN_A6));
    ce_outpin_deinit(&out);
    CHECK(ce_pin_owner(&repo, PIN_A6) == 0);

    /* duplicateOutputDefaultWriteAndFailedClaimantCleanup: rusEFI writes the default
     * level before checking ownership (the pin goes false), lets the failed claimant write
     * the pin and remove the owner; cefi does none of that */
    ce_pinrepo_init(&repo, 0, 0);
    ce_outpin_zero(&out, &repo);
    ce_outpin_zero(&failed, &repo);
    EQ(ce_outpin_init(&out, "issue10311 original output", PIN_A6, CE_OM_DEFAULT), 0);
    ce_outpin_set(&out, 1);
    CHECK(ce_pin_read(&repo, PIN_A6));
    EQ(ce_outpin_init(&failed, "issue10311 duplicate output", PIN_A6, CE_OM_DEFAULT), -4);
    CHECK(strcmp(ce_pin_owner(&repo, PIN_A6), "issue10311 original output") == 0);
    EQ(failed.pin, CE_PIN_UNASSIGNED);
    CHECK(ce_pin_read(&repo, PIN_A6));                      /* rusEFI: false */
    ce_outpin_set(&failed, 0);                              /* not connected: no write */
    CHECK(ce_pin_read(&repo, PIN_A6));
    ce_outpin_deinit(&failed);
    CHECK(strcmp(ce_pin_owner(&repo, PIN_A6), "issue10311 original output") == 0);
    ce_outpin_deinit(&out);
    CHECK(ce_pin_owner(&repo, PIN_A6) == 0);

    /* sameOutputObjectReinit: rusEFI raises a duplicate claim ("wrongly"), cefi does not */
    ce_pinrepo_init(&repo, 0, 0);
    ce_outpin_zero(&out, &repo);
    EQ(ce_outpin_init(&out, "issue10311 same output", PIN_A6, CE_OM_DEFAULT), 0);
    EQ(ce_outpin_init(&out, "issue10311 same output", PIN_A6, CE_OM_DEFAULT), 0);
    EQ(repo.err.count, 0);
    CHECK(strcmp(ce_pin_owner(&repo, PIN_A6), "issue10311 same output") == 0);
    EQ(out.pin, PIN_A6);

    /* cefi: pin index and validity */
    EQ(ce_pin_index(&repo, CE_PIN_UNASSIGNED), -1);
    EQ(ce_pin_index(&repo, CE_PIN_ONCHIP_FIRST), 0);
    EQ(ce_pin_index(&repo, CE_PIN_LAST), CE_PIN_TOTAL - 1);
    EQ(ce_pin_index(&repo, (p_u16)(CE_PIN_LAST + 1)), -1);
    CHECK(!ce_pin_valid(&repo, CE_PIN_UNASSIGNED));
    CHECK(!ce_pin_valid(&repo, CE_PIN_INVALID));
    CHECK(ce_pin_valid(&repo, CE_PIN_ONCHIP_FIRST));
    CHECK(!ce_pin_valid(&repo, (p_u16)(CE_PIN_LAST + 1)));
    CHECK(ce_pin_is_onchip(&repo, CE_PIN_ONCHIP_LAST));
    CHECK(!ce_pin_is_onchip(&repo, CE_PIN_ONCHIP_LAST + 1));
    CHECK(ce_pin_is_ext(&repo, CE_PIN_ONCHIP_LAST + 1));
    /* marking an invalid pin used is refused without an error report */
    CHECK(ce_pin_mark_used(&repo, CE_PIN_UNASSIGNED, "x"));
    EQ(repo.err.count, 0);
}

/* ---- external pins through OutputPin ---- */

typedef struct ext_chip {
    int mode, value, writes;
    int diag;
} ext_chip;

static int ex_init(void *ctx)
{
    (void)ctx;
    return 0;
}

static int ex_mode(void *ctx, unsigned pin, int mode)
{
    ext_chip *e = (ext_chip *)ctx;
    (void)pin;
    e->mode = mode;
    return 0;
}

static int ex_write(void *ctx, unsigned pin, int v)
{
    ext_chip *e = (ext_chip *)ctx;
    (void)pin;
    e->value = v;
    e->writes++;
    return 0;
}

static int ex_read(void *ctx, unsigned pin)
{
    ext_chip *e = (ext_chip *)ctx;
    (void)pin;
    return e->value;
}

static int ex_diag(void *ctx, unsigned pin)
{
    ext_chip *e = (ext_chip *)ctx;
    (void)pin;
    return e->diag;
}

static void test_ext_outpin(void)
{
    ce_gpio_hub hub;
    ce_pinrepo repo;
    ce_gpio_chip chip;
    ext_chip e;
    ce_outpin o;
    static const char *const names[4] = { "A", 0, "C", "D" };
    char buf[32];
    p_u16 p;

    ce_gpio_hub_init(&hub);
    e.mode = -1; e.value = -1; e.writes = 0; e.diag = CE_DIAG_OPEN | CE_DIAG_OVERLOAD;
    chip_zero(&chip);
    chip.ctx = &e;
    chip.init = ex_init;
    chip.set_pad_mode = ex_mode;
    chip.write_pad = ex_write;
    chip.read_pad = ex_read;
    chip.get_diag = ex_diag;
    EQ(ce_gpio_register(&hub, BASE0, "tle", &chip, 4), BASE0);
    ce_pinrepo_init(&repo, &hub, 0);
    ce_outpin_zero(&o, &repo);
    p = (p_u16)(BASE0 + 2);

    /* a pin of a chip nobody registered */
    EQ(ce_outpin_init(&o, "nochip", (p_u16)(BASE0 + 50), CE_OM_DEFAULT), -3);
    EQ(repo.err.last_code, CE_ERR_PIN_NO_CHIP);

    EQ(ce_outpin_init(&o, "inj", p, CE_OM_INVERTED), 0);
    EQ(e.mode, CE_PAD_OUTPUT_PUSHPULL);
    EQ(e.value, 0);                     /* external pins get the logic value */
    ce_outpin_set(&o, 1);
    EQ(e.value, 1);
    CHECK(ce_pin_read(&repo, p));
    EQ(ce_outpin_diag(&o), CE_DIAG_OPEN | CE_DIAG_OVERLOAD);
    ce_outpin_deinit(&o);
    EQ(e.mode, CE_PAD_INPUT_PULLUP);    /* efiSetPadUnused */
    CHECK(ce_pin_owner(&repo, p) == 0);

    EQ(ce_outpin_init(&o, "od", p, CE_OM_OPENDRAIN), 0);
    EQ(e.mode, CE_PAD_OUTPUT_OPENDRAIN);
    ce_outpin_deinit(&o);
    EQ(ce_outpin_init(&o, "bad", p, 9), -2);
    EQ(repo.err.last_code, CE_ERR_PIN_MODE);

    /* names: on-chip "PA0", ext "ext:chip.N" or the pin name */
    CHECK(strcmp(ce_pin_name(&repo, buf, sizeof(buf), PIN_A6), "PA6") == 0);
    CHECK(strcmp(ce_pin_name(&repo, buf, sizeof(buf), PIN_B5), "PB5") == 0);
    CHECK(strcmp(ce_pin_name(&repo, buf, sizeof(buf), CE_PIN_UNASSIGNED), "NONE") == 0);
    CHECK(strcmp(ce_pin_name(&repo, buf, sizeof(buf), CE_PIN_INVALID), "INVALID") == 0);
    CHECK(strcmp(ce_pin_name(&repo, buf, sizeof(buf), p), "ext:tle.2") == 0);
    EQ(ce_gpio_set_pin_names(&hub, BASE0, names), 0);
    CHECK(strcmp(ce_pin_name(&repo, buf, sizeof(buf), p), "ext:C") == 0);
    CHECK(strcmp(ce_pin_name(&repo, buf, sizeof(buf), (p_u16)(BASE0 + 1)), "ext:tle.1") == 0);
    CHECK(ce_gpio_pin_name(&hub, (p_u16)(BASE0 + 3)) != 0);
    EQ(ce_gpio_set_pin_names(&hub, 5, names), -113);

    /* in a hard fault no external output is written */
    hub.in_fault = 1;
    EQ(ce_gpio_write_pad(&hub, p, 1), -130);
    hub.in_fault = 0;

    /* input modes */
    CHECK(ce_input_inverted(CE_PI_INVERTED_PULLUP));
    CHECK(!ce_input_inverted(CE_PI_PULLUP));
    EQ(ce_input_pad_mode(CE_PI_INVERTED_PULLDOWN), CE_PAD_INPUT_PULLDOWN);
    EQ(ce_input_pad_mode(CE_PI_INVERTED_PULLUP), CE_PAD_INPUT_PULLUP);
    EQ(ce_input_pad_mode(CE_PI_DEFAULT), CE_PAD_INPUT);
    e.value = 1;
    CHECK(ce_pin_read_mode(&repo, p, CE_PI_DEFAULT));
    CHECK(!ce_pin_read_mode(&repo, p, CE_PI_INVERTED_DEFAULT));
}

/* ---- fatal init, diag strings ---- */

static void test_misc_gpio(void)
{
    ce_gpio_hub hub;
    ce_gpio_chip c3;
    char buf[64];

    /* production: a chip that fails to init is a critical error and stays registered */
    ce_gpio_hub_init(&hub);
    hub.fatal_init = 1;
    chip_zero(&c3);
    c3.init = chip3_init;
    EQ(ce_gpio_register(&hub, BASE0, "bad", &c3, 4), BASE0);
    EQ(ce_gpio_init_all(&hub), 0);
    EQ(hub.err.count, 1);
    EQ(hub.err.last_code, CE_ERR_CHIP_INIT);
    EQ(ce_gpio_total_pins(&hub), 4);
    /* a chip without init is a failure too */
    ce_gpio_hub_init(&hub);
    c3.init = 0;
    EQ(ce_gpio_register(&hub, BASE0, "noinit", &c3, 4), BASE0);
    EQ(ce_gpio_init_all(&hub), 0);

    /* pinDiag2string */
    EQ(ce_gpio_diag_string(buf, sizeof(buf), CE_DIAG_OK), 2);
    CHECK(strcmp(buf, "Ok") == 0);
    CHECK(ce_gpio_diag_string(buf, sizeof(buf), CE_DIAG_UNKNOWN) > 0);
    CHECK(strcmp(buf, "INVALID") == 0);
    (void)ce_gpio_diag_string(buf, sizeof(buf), CE_DIAG_OPEN | CE_DIAG_SHORT_TO_BAT);
    CHECK(strcmp(buf, "open_load short_to_bat ") == 0);
    (void)ce_gpio_diag_string(buf, sizeof(buf), CE_DIAG_DRIVER_OFF | CE_DIAG_DRIVER_OVERTEMP);
    CHECK(strcmp(buf, "driver_off overtemp") == 0);
    (void)ce_gpio_diag_string(buf, 8, CE_DIAG_OPEN | CE_DIAG_SHORT_TO_GND);
    CHECK(strcmp(buf, "open_lo") == 0);
}

/* ---- protected GPIO ---- */

typedef struct pg_env {
    int mode[CE_PROTGPIO_CHANNELS];
    int out[CE_PROTGPIO_CHANNELS];
    float volts[CE_PROTGPIO_CHANNELS];
    int have[CE_PROTGPIO_CHANNELS];
} pg_env;

static void pg_mode(void *ctx, unsigned ch, p_u16 pin, int enable)
{
    pg_env *e = (pg_env *)ctx;
    (void)pin;
    e->mode[ch] = enable;
}

static void pg_write(void *ctx, unsigned ch, int value)
{
    ((pg_env *)ctx)->out[ch] = value;
}

static int pg_adc(void *ctx, int sense, float *volts)
{
    pg_env *e = (pg_env *)ctx;
    if (!e->have[sense]) {
        return 0;
    }
    *volts = e->volts[sense];
    return 1;
}

static void test_protected(void)
{
    ce_gpio_hub hub;
    ce_protgpio pg;
    ce_protgpio_cfg cfg[CE_PROTGPIO_CHANNELS];
    ce_protgpio_hw hw;
    pg_env e;
    int i;

    ce_gpio_hub_init(&hub);
    for (i = 0; i < CE_PROTGPIO_CHANNELS; i++) {
        cfg[i].pin = (p_u16)(PIN_A6 + i);
        cfg[i].sense_channel = i;
        cfg[i].amps_per_volt = 10.0f;
        cfg[i].max_amps = 5.0f;
        e.mode[i] = 0; e.out[i] = 0; e.volts[i] = 0.1f; e.have[i] = 1;
    }
    hw.ctx = &e;
    hw.set_output_mode = pg_mode;
    hw.write = pg_write;
    hw.adc_volts = pg_adc;
    EQ(ce_protgpio_add(&pg, &hub, BASE0, cfg, &hw), BASE0);
    EQ(ce_gpio_init_all(&hub), CE_PROTGPIO_CHANNELS);

    EQ(ce_gpio_set_pad_mode(&hub, BASE0 + 1, CE_PAD_OUTPUT_PUSHPULL), 0);
    EQ(e.mode[1], 1);
    EQ(ce_gpio_write_pad(&hub, BASE0 + 1, 1), 0);
    EQ(e.out[1], 1);
    EQ(ce_gpio_read_pad(&hub, BASE0 + 1), 1);
    EQ(ce_gpio_get_diag(&hub, BASE0 + 1), CE_DIAG_OK);
    /* an output that is not enabled keeps the value but does not drive anything */
    EQ(ce_gpio_write_pad(&hub, BASE0 + 2, 1), 0);
    EQ(e.out[2], 0);
    EQ(ce_gpio_read_pad(&hub, BASE0 + 2), 1);
    /* and starts low when it becomes an output (OutputPin::initPin) */
    e.out[2] = 1;
    EQ(ce_gpio_set_pad_mode(&hub, BASE0 + 2, CE_PAD_OUTPUT_PUSHPULL), 0);
    EQ(e.mode[2], 1);
    EQ(e.out[2], 0);
    EQ(ce_gpio_read_pad(&hub, BASE0 + 2), 0);

    /* 0.1 V * 10 A/V = 1 A: below 5 A, stays on */
    ce_protgpio_check(&pg);
    EQ(e.out[1], 1);
    /* 0.6 V: 6 A over the limit: shut off */
    e.volts[1] = 0.6f;
    ce_protgpio_check(&pg);
    EQ(e.out[1], 0);
    EQ(ce_gpio_read_pad(&hub, BASE0 + 1), 0);
    /* exactly the limit is not over it */
    EQ(ce_gpio_write_pad(&hub, BASE0 + 1, 1), 0);
    e.volts[1] = 0.5f;
    ce_protgpio_check(&pg);
    EQ(e.out[1], 1);
    /* no reading: shut off */
    e.have[1] = 0;
    ce_protgpio_check(&pg);
    EQ(e.out[1], 0);
    /* another mode releases the output */
    EQ(ce_gpio_set_pad_mode(&hub, BASE0 + 1, CE_PAD_INPUT), 0);
    EQ(e.mode[1], 0);
    /* out of range pins */
    EQ(ce_gpio_write_pad(&hub, BASE0 + 8, 1), -108);
    EQ(ce_gpio_set_pad_mode(&hub, BASE0 + 8, CE_PAD_INPUT), -107);

    /* not registered: nothing happens */
    {
        ce_gpio_hub hub2;
        ce_protgpio pg2;
        ce_gpio_chip c;

        ce_gpio_hub_init(&hub2);
        chip_zero(&c);
        c.init = good_init;
        EQ(ce_gpio_register(&hub2, BASE0, "taken", &c, 8), BASE0);
        CHECK(ce_protgpio_add(&pg2, &hub2, BASE0, cfg, &hw) < 0);
        e.out[3] = 1;
        ce_protgpio_check(&pg2);
        EQ(e.out[3], 1);
    }
}

/* startSmartCsPins / stopSmartCsPins */
static void test_smartcs(void)
{
    ce_pinrepo repo;
    ce_smartcs cs, cs2, cs3;

    ce_pinrepo_init(&repo, 0, 0);
    /* a ce_smartcs must be zeroed before its first start (see ce_smartgpio.h) */
    memset(&cs, 0, sizeof(cs));
    memset(&cs2, 0, sizeof(cs2));
    memset(&cs3, 0, sizeof(cs3));
    /* default mode: not selected = pin high */
    ce_smartcs_start(&cs, &repo, "tle8888 CS", PIN_A6, CE_OM_DEFAULT);
    CHECK(ce_pin_read(&repo, PIN_A6));
    CHECK(strcmp(ce_pin_owner(&repo, PIN_A6), "tle8888 CS") == 0);
    /* inverted: logic 1 is electrical 0 */
    ce_smartcs_start(&cs2, &repo, "mc33972 CS", PIN_B5, CE_OM_INVERTED);
    CHECK(!ce_pin_read(&repo, PIN_B5));
    /* a chip that is not on this board has no CS pin */
    ce_smartcs_start(&cs3, &repo, "tle6240 CS", CE_PIN_UNASSIGNED, CE_OM_DEFAULT);
    EQ(cs3.pin.pin, CE_PIN_UNASSIGNED);
    EQ(repo.err.count, 0);
    /* a second start on the same pin without stop keeps the claim: no error */
    ce_smartcs_start(&cs, &repo, "tle8888 CS", PIN_A6, CE_OM_DEFAULT);
    EQ(repo.err.count, 0);
    CHECK(strcmp(ce_pin_owner(&repo, PIN_A6), "tle8888 CS") == 0);
    /* a start on another pin without stop is a reassignment (rusEFI firmwareError) */
    ce_smartcs_start(&cs, &repo, "tle8888 CS", PIN_A6 + 1, CE_OM_DEFAULT);
    EQ(repo.err.count, 1);
    EQ(repo.err.last_code, CE_ERR_PIN_REASSIGN);
    CHECK(ce_pin_owner(&repo, PIN_A6 + 1) == 0);
    EQ(cs.pin.pin, PIN_A6);
    repo.err.count = 0;
    ce_smartcs_stop(&cs);
    CHECK(ce_pin_owner(&repo, PIN_A6) == 0);
    ce_smartcs_stop(&cs2);
    ce_smartcs_stop(&cs3);
    /* a CS pin that someone else owns is reported */
    ce_pin_set_pad_mode(&repo, "other", PIN_A6, 0);
    ce_smartcs_start(&cs, &repo, "tle8888 CS", PIN_A6, CE_OM_DEFAULT);
    EQ(repo.err.count, 1);
}

/* the toggle counter restarts at init (rusEFI initPin under EFI_UNIT_TEST) */
static void test_toggles_reinit(void)
{
    ce_pinrepo repo;
    ce_outpin o;

    ce_pinrepo_init(&repo, 0, 0);
    ce_outpin_zero(&o, &repo);
    EQ(ce_outpin_init(&o, "t", PIN_A6, CE_OM_DEFAULT), 0);
    EQ(o.toggles, 1);
    ce_outpin_set(&o, 1);
    ce_outpin_set(&o, 0);
    ce_outpin_set(&o, 1);
    EQ(o.toggles, 4);
    EQ(ce_outpin_init(&o, "t", PIN_A6, CE_OM_DEFAULT), 0);
    EQ(o.toggles, 1);
}

/* the startup self-check: an on-chip push-pull pin must read back as logical 0 */
typedef struct hwv { int level; } hwv;
static int hwv_read(void *ctx, p_u16 pin)
{
    (void)pin;
    return ((hwv *)ctx)->level;
}

static void test_hw_validation(void)
{
    ce_pinrepo repo;
    ce_pin_hw hw;
    hwv v;
    ce_outpin o;

    v.level = 1;
    hw.ctx = &v;
    hw.set_mode = 0;
    hw.write = 0;
    hw.read = hwv_read;
    /* push-pull reading back 1: fails, no owner */
    ce_pinrepo_init(&repo, 0, &hw);
    ce_outpin_zero(&o, &repo);
    EQ(ce_outpin_init(&o, "t", PIN_A6, CE_OM_DEFAULT), -5);
    EQ(repo.err.last_code, CE_ERR_HW_VALIDATION);
    EQ(repo.err.count, 1);
    CHECK(ce_pin_owner(&repo, PIN_A6) == 0);
    EQ(o.pin, CE_PIN_UNASSIGNED);
    /* inverted: electrical 1 is logical 0, passes */
    ce_pinrepo_init(&repo, 0, &hw);
    ce_outpin_zero(&o, &repo);
    EQ(ce_outpin_init(&o, "t", PIN_A6, CE_OM_INVERTED), 0);
    EQ(repo.err.count, 0);
    CHECK(ce_pin_owner(&repo, PIN_A6) != 0);
    /* open drain is not checked */
    ce_pinrepo_init(&repo, 0, &hw);
    ce_outpin_zero(&o, &repo);
    EQ(ce_outpin_init(&o, "t", PIN_A6, CE_OM_OPENDRAIN), 0);
    EQ(repo.err.count, 0);
    /* reading 0: push-pull passes */
    v.level = 0;
    ce_pinrepo_init(&repo, 0, &hw);
    ce_outpin_zero(&o, &repo);
    EQ(ce_outpin_init(&o, "t", PIN_A6, CE_OM_DEFAULT), 0);
    EQ(repo.err.count, 0);
}

/* unregistering a chip frees the external PWMs that point at it */
static void test_pwm_unregister(void)
{
    ce_gpio_hub hub;
    ce_gpio_chip chip, chip2;
    rec_pwm r, r2;
    ce_gpio_pwm *pwm;
    int calls;

    ce_gpio_hub_init(&hub);
    chip_zero(&chip);
    chip.ctx = &r;
    chip.init = rec_init;
    chip.set_pad_pwm = rec_pwm_fn;
    r.last_f = 0.0f; r.last_d = 0.0f; r.calls = 0; r.bad_pin = 0; r.max_f = 0.0f;
    EQ(ce_gpio_register(&hub, CE_PIN_HBRIDGE_1_OUT, "H-bridge", &chip, 1), CE_PIN_HBRIDGE_1_OUT);
    EQ(ce_gpio_init_all(&hub), 1);
    pwm = ce_gpio_try_init_pwm(&hub, "lua", CE_PIN_HBRIDGE_1_OUT, 100.0f, 0.5f);
    CHECK(pwm != 0);
    EQ(ce_gpio_unregister(&hub, CE_PIN_HBRIDGE_1_OUT), 0);
    /* no crash, no call */
    calls = r.calls;
    ce_gpio_pwm_set_duty(pwm, 0.2f);
    CHECK(!ce_gpio_pwm_set_frequency(pwm, 200.0f));
    EQ(r.calls, calls);
    /* a new chip in the same slot is not driven by the old PWM */
    chip2 = chip;
    chip2.ctx = &r2;
    r2 = r;
    r2.calls = 0;
    EQ(ce_gpio_register(&hub, CE_PIN_HBRIDGE_1_OUT, "other", &chip2, 1), CE_PIN_HBRIDGE_1_OUT);
    ce_gpio_pwm_set_duty(pwm, 0.3f);
    EQ(r2.calls, 0);
}

void test_gpio(void)
{
    test_toggles_reinit();
    test_hw_validation();
    test_pwm_unregister();
    test_gpioext();
    test_register_errors();
    test_ext_pwm();
    test_pinrepo();
    test_issue10311();
    test_ext_outpin();
    test_misc_gpio();
    test_protected();
    test_smartcs();
    t_mix_u32((p_u32)t_pass);
}

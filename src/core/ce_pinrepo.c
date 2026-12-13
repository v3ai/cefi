/* ce_pinrepo.c - pin repository and output pin (universal C).
 * Translated from rusEFI firmware/hw_layer/pin_repository.cpp, io_pins.cpp and
 * controllers/system/efi_gpio.cpp (OutputPin) at 4185dc5, (C) rusEFI contributors,
 * GPL v3. See ce_pinrepo.h.
 * Deviation (rusEFI issue #10311, which its tests pin down as "current bugs"): a failed
 * claim never touches the pin. rusEFI's OutputPin::initPin writes the default level,
 * remembers the pin and lets deInit() release the OWNER's registry entry; here initPin
 * claims the pin first, and on a conflict returns with the object and the hardware
 * unchanged. Re-initialising the same object on the same pin is allowed (mode change)
 * without a duplicate-claim error. */
#include "ce_pinrepo.h"

void ce_pinrepo_init(ce_pinrepo *r, ce_gpio_hub *hub, const ce_pin_hw *hw)
{
    int i;

    for (i = 0; i < CE_PIN_TOTAL; i++) {
        r->used[i] = 0;
        r->mock[i] = 0;
    }
    r->hub = hub;
    if (hw) {
        r->hw = *hw;
    } else {
        r->hw.ctx = 0;
        r->hw.set_mode = 0;
        r->hw.write = 0;
        r->hw.read = 0;
    }
    r->onchip_first = hub ? hub->onchip_first : (p_u16)CE_PIN_ONCHIP_FIRST;
    r->onchip_last = hub ? hub->onchip_last : (p_u16)CE_PIN_ONCHIP_LAST;
    r->last = hub ? hub->last : (p_u16)CE_PIN_LAST;
    r->err.count = 0;
    r->err.last_code = 0;
    r->err.last_msg = 0;
    r->err.hook = 0;
    r->err.ctx = 0;
}

p_bool ce_pin_valid(const ce_pinrepo *r, p_u16 pin)
{
    if (pin == CE_PIN_UNASSIGNED || pin == CE_PIN_INVALID) {
        return P_FALSE;
    }
    return pin <= r->last;      /* beyond: "something terribly wrong" */
}

int ce_pin_index(const ce_pinrepo *r, p_u16 pin)
{
    if (pin < r->onchip_first) {
        return -1;
    }
    if ((int)(pin - r->onchip_first) >= (int)(r->last - r->onchip_first) + 1) {
        return -1;
    }
    return (int)(pin - r->onchip_first);
}

p_bool ce_pin_is_onchip(const ce_pinrepo *r, p_u16 pin)
{
    return pin >= r->onchip_first && pin <= r->onchip_last;
}

p_bool ce_pin_is_ext(const ce_pinrepo *r, p_u16 pin)
{
    return pin > r->onchip_last;
}

p_bool ce_pin_mark_used(ce_pinrepo *r, p_u16 pin, const char *msg)
{
    int index = ce_pin_index(r, pin);

    if (index < 0) {
        return P_TRUE;
    }
    if (index < CE_PIN_TOTAL && r->used[index] != 0) {
        /* rusEFI: criticalError("Pin required by msg but is used by ...") */
        ce_drv_error(&r->err, CE_ERR_PIN_USED, msg);
        return P_TRUE;
    }
    if (index >= CE_PIN_TOTAL) {
        return P_TRUE;
    }
    r->used[index] = msg;
    return P_FALSE;
}

void ce_pin_mark_unused(ce_pinrepo *r, p_u16 pin)
{
    int index = ce_pin_index(r, pin);

    if (index < 0 || index >= CE_PIN_TOTAL) {
        return;
    }
    r->used[index] = 0;
}

const char *ce_pin_owner(const ce_pinrepo *r, p_u16 pin)
{
    int index = ce_pin_index(r, pin);

    if (index < 0 || index >= CE_PIN_TOTAL) {
        return 0;
    }
    return r->used[index];
}

void ce_pin_set_pad_mode_noclaim(ce_pinrepo *r, p_u16 pin, int mode)
{
    if (ce_pin_is_onchip(r, pin)) {
        if (r->hw.set_mode) {
            r->hw.set_mode(r->hw.ctx, pin, mode);
        }
    } else if (r->hub) {
        (void)ce_gpio_set_pad_mode(r->hub, pin, mode);
    }
}

void ce_pin_set_pad_mode(ce_pinrepo *r, const char *msg, p_u16 pin, int mode)
{
    if (!ce_pin_valid(r, pin)) {
        return;     /* No pin configured, nothing to do here. */
    }
    if (!ce_pin_mark_used(r, pin, msg)) {
        ce_pin_set_pad_mode_noclaim(r, pin, mode);
    }
}

void ce_pin_set_unused(ce_pinrepo *r, p_u16 pin)
{
    if (ce_pin_valid(r, pin)) {
        /* input with pull up */
        if (ce_pin_is_onchip(r, pin)) {
            if (r->hw.set_mode) {
                r->hw.set_mode(r->hw.ctx, pin, CE_PAD_INPUT_PULLUP);
            }
            if (r->hw.write) {
                r->hw.write(r->hw.ctx, pin, 0);
            }
        } else if (r->hub) {
            (void)ce_gpio_set_pad_mode(r->hub, pin, CE_PAD_INPUT_PULLUP);
        }
    }
    ce_pin_mark_unused(r, pin);
}

p_bool ce_pin_read(ce_pinrepo *r, p_u16 pin)
{
    int index;

    if (!ce_pin_valid(r, pin)) {
        return P_FALSE;
    }
    if (ce_pin_is_onchip(r, pin)) {
        if (r->hw.read) {
            return r->hw.read(r->hw.ctx, pin) ? P_TRUE : P_FALSE;
        }
    } else if (r->hub) {
        return ce_gpio_read_pad(r->hub, pin) > 0 ? P_TRUE : P_FALSE;
    }
    index = ce_pin_index(r, pin);
    return (index >= 0 && index < CE_PIN_TOTAL && r->mock[index]) ? P_TRUE : P_FALSE;
}

p_bool ce_input_inverted(int input_mode)
{
    return input_mode == CE_PI_INVERTED_DEFAULT || input_mode == CE_PI_INVERTED_PULLUP ||
           input_mode == CE_PI_INVERTED_PULLDOWN;
}

p_bool ce_pin_read_mode(ce_pinrepo *r, p_u16 pin, int input_mode)
{
    return (ce_pin_read(r, pin) != 0) != (ce_input_inverted(input_mode) != 0);
}

int ce_input_pad_mode(int input_mode)
{
    switch (input_mode) {
    case CE_PI_PULLUP:
    case CE_PI_INVERTED_PULLUP:
        return CE_PAD_INPUT_PULLUP;
    case CE_PI_PULLDOWN:
    case CE_PI_INVERTED_PULLDOWN:
        return CE_PAD_INPUT_PULLDOWN;
    default:
        return CE_PAD_INPUT;
    }
}

static size_t put(char *buf, size_t size, size_t n, const char *s)
{
    while (*s && n + 1 < size) {
        buf[n++] = *s++;
    }
    buf[n] = 0;
    return n;
}

static size_t put_uint(char *buf, size_t size, size_t n, unsigned v)
{
    char t[12];
    int k = 0;

    do {
        t[k++] = (char)('0' + (int)(v % 10u));
        v /= 10u;
    } while (v && k < 11);
    while (k && n + 1 < size) {
        buf[n++] = t[--k];
    }
    buf[n] = 0;
    return n;
}

const char *ce_pin_name(const ce_pinrepo *r, char *buf, size_t size, p_u16 pin)
{
    size_t n = 0;

    if (size == 0) {
        return buf;
    }
    buf[0] = 0;
    if (pin == CE_PIN_INVALID) {
        put(buf, size, 0, "INVALID");
    } else if (pin == CE_PIN_UNASSIGNED) {
        put(buf, size, 0, "NONE");
    } else if (ce_pin_is_onchip(r, pin)) {
        unsigned off = (unsigned)(pin - r->onchip_first);
        char port[3];

        port[0] = 'P';
        port[1] = (char)('A' + (int)(off / 16u));
        port[2] = 0;
        n = put(buf, size, 0, port);
        put_uint(buf, size, n, off % 16u);
    } else if (r->hub) {
        const char *pn = ce_gpio_pin_name(r->hub, pin);

        n = put(buf, size, 0, "ext:");
        if (pn) {
            put(buf, size, n, pn);
        } else {
            const char *cn = ce_gpio_chip_name(r->hub, pin);
            n = put(buf, size, n, cn ? cn : "(null)");
            n = put(buf, size, n, ".");
            put_uint(buf, size, n, (unsigned)ce_gpio_pin_offset(r->hub, pin));
        }
    } else {
        put(buf, size, 0, "unexpected");
    }
    return buf;
}

/* ---- OutputPin ---------------------------------------------------------------------- */

void ce_outpin_zero(ce_outpin *o, ce_pinrepo *repo)
{
    o->repo = repo;
    o->pin = CE_PIN_UNASSIGNED;
    o->mode = CE_OM_DEFAULT;
    o->ext = 0;
    o->claimed = 0;
    o->logic = CE_OUTPIN_INITIAL;
    o->toggles = 0;
}

int ce_outpin_electrical(int logic_value, int mode)
{
    if (logic_value) {
        return (mode == CE_OM_DEFAULT || mode == CE_OM_OPENDRAIN) ? 1 : 0;
    }
    return (mode == CE_OM_INVERTED || mode == CE_OM_OPENDRAIN_INVERTED) ? 1 : 0;
}

void ce_outpin_set(ce_outpin *o, int logic_value)
{
    ce_pinrepo *r = o->repo;
    int electrical, index;

    /* Deviation: any non-zero value is logical 1. rusEFI stores the raw int, so setValue(2)
     * makes getLogicValue() (== 1) false and drives a bogus electrical value; callers here
     * are bool-like and a pad cannot be driven to 2. */
    logic_value = logic_value ? 1 : 0;
    if (o->logic != logic_value) {
        o->toggles++;
    }
    /* Always store the current logical value of the pin, so it can be used internally even
     * if not connected to a real hardware pin */
    o->logic = logic_value;
    if (!ce_pin_valid(r, o->pin)) {
        return;
    }
    electrical = ce_outpin_electrical(logic_value, o->mode);
    if (o->ext && r->hub) {
        (void)ce_gpio_write_pad(r->hub, o->pin, logic_value);   /* TODO in rusEFI: check */
    } else if (!o->ext && r->hw.write) {
        r->hw.write(r->hw.ctx, o->pin, electrical);
    } else {
        index = ce_pin_index(r, o->pin);
        if (index >= 0 && index < CE_PIN_TOTAL) {
            r->mock[index] = (unsigned char)electrical;
        }
    }
}

p_bool ce_outpin_get(const ce_outpin *o)
{
    return o->logic == 1;
}

p_bool ce_outpin_getandset(ce_outpin *o, int logic_value)
{
    p_bool old = ce_outpin_get(o);
    ce_outpin_set(o, logic_value);
    return old;
}

void ce_outpin_toggle(ce_outpin *o)
{
    ce_outpin_set(o, !ce_outpin_get(o));
}

int ce_outpin_init(ce_outpin *o, const char *msg, p_u16 pin, int mode)
{
    ce_pinrepo *r = o->repo;
    int pad;
    int ext;

    /* as rusEFI's initPin under EFI_UNIT_TEST (efi_gpio.cpp), where the counter exists */
    o->toggles = 0;
    if (!ce_pin_valid(r, pin)) {
        return 0;
    }
    /* This OutputPin must not be on another pin: call deinit first */
    if (ce_pin_valid(r, o->pin) && o->pin != pin) {
        ce_drv_error(&r->err, CE_ERR_PIN_REASSIGN, msg);
        return -1;
    }
    if (mode < CE_OM_DEFAULT || mode > CE_OM_OPENDRAIN_INVERTED) {
        ce_drv_error(&r->err, CE_ERR_PIN_MODE, msg);
        return -2;
    }
    ext = !ce_pin_is_onchip(r, pin);
    if (ext) {
        if (!r->hub || !ce_gpio_chip_name(r->hub, pin)) {
            ce_drv_error(&r->err, CE_ERR_PIN_NO_CHIP, msg);
            return -3;
        }
    }
    /* claim the pin before anything is written to it (see the deviation note above) */
    if (!(o->claimed && o->pin == pin)) {
        if (ce_pin_mark_used(r, pin, msg)) {
            return -4;
        }
        o->claimed = 1;
    }
    o->pin = pin;
    o->ext = ext;
    /* The pin is set to a known state BEFORE it is enabled as an output; enabling it then
     * setting it could drive a brief mystery state (potentially dangerous). */
    o->mode = mode;
    ce_outpin_set(o, 0);
    /* (the INITIAL -> 0 change of the default state counts, so a freshly initialised pin
     * has pinToggleCounter 1, as in rusEFI) */
    pad = (mode == CE_OM_DEFAULT || mode == CE_OM_INVERTED) ? CE_PAD_OUTPUT_PUSHPULL
                                                           : CE_PAD_OUTPUT_OPENDRAIN;
    ce_pin_set_pad_mode_noclaim(r, pin, pad);
    /* rusEFI production startup self-check (DISABLE_PIN_STATE_VALIDATION not set): an
     * on-chip push-pull pin must read back as logical 0, else criticalError "HARDWARE
     * VALIDATION FAILED" and the pin is deinitialised so that things don't catch fire.
     * Needs a ce_pin_hw.read; open drain modes are not checked (a todo in rusEFI too). */
    if (!ext && r->hw.read && (mode == CE_OM_DEFAULT || mode == CE_OM_INVERTED)) {
        int actual = r->hw.read(r->hw.ctx, pin) ? 1 : 0;
        int logical = (mode == CE_OM_INVERTED) ? !actual : actual;

        if (logical) {
            ce_drv_error(&r->err, CE_ERR_HW_VALIDATION, msg);
            ce_outpin_deinit(o);
            return -5;
        }
    }
    return 0;
}

void ce_outpin_deinit(ce_outpin *o)
{
    ce_pinrepo *r = o->repo;

    if (!ce_pin_valid(r, o->pin)) {
        return;
    }
    if (o->claimed) {
        ce_pin_set_unused(r, o->pin);
        o->claimed = 0;
    }
    o->ext = 0;
    /* Clear the pin so that it won't get set any more */
    o->pin = CE_PIN_UNASSIGNED;
}

int ce_outpin_diag(const ce_outpin *o)
{
    if (o->repo->hub && !ce_pin_is_onchip(o->repo, o->pin)) {
        return ce_gpio_get_diag(o->repo->hub, o->pin);
    }
    return CE_DIAG_UNKNOWN;
}

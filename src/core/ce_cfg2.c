/* ce_cfg2.c - tune page 2: the area table and the hooks every area provides. */
#include "ce_cfg.h"
#include "ce_engine.h"

#define AREA(id, title, N) \
    { id, title, CE_P2_##N##_OFF, CE_P2_##N##_SIZE, CE_P2_##N##_OCH_OFF, CE_P2_##N##_OCH_SIZE }

const ce_p2_area ce_p2_areas[CE_P2_NAREAS] = {
    AREA("knock", "Knock (page 2)", KNOCK),
    AREA("ign",   "Ignition (page 2)", IGN),
    AREA("idle",  "Idle (page 2)", IDLE),
    AREA("prot",  "Protections (page 2)", PROT),
    AREA("sens",  "Sensors (page 2)", SENS),
    AREA("fuel2", "Fuel 2 (page 2)", FUEL2),
    AREA("boost", "Boost (page 2)", BOOST),
    AREA("log",   "Tooth and composite logger (page 2)", LOG),
    AREA("misc",  "Instant rpm and miscellaneous (page 2)", MISC),
    AREA("sys",   "Page 2 system and demonstration", SYS)
};

/* every area's factory settings (c is already zeroed) */
void ce_cfg2_defaults(ce_cfg *c)
{
    ce_p2_knock_defaults(c);
    ce_p2_ign_defaults(c);
    ce_p2_idle_defaults(c);
    ce_p2_prot_defaults(c);
    ce_p2_sens_defaults(c);
    ce_p2_fuel2_defaults(c);
    ce_p2_boost_defaults(c);
    ce_p2_log_defaults(c);
    ce_p2_misc_defaults(c);
    ce_p2_sys_defaults(c);
}

/* the first area's complaint, or NULL (every field's range is checked first, in
   ce_cfg_check) */
const char *ce_cfg2_check(const ce_cfg *c)
{
    const char *w;

#define CHECK_AREA(f) w = f(c); if (w != 0) return w
    CHECK_AREA(ce_p2_knock_check);
    CHECK_AREA(ce_p2_ign_check);
    CHECK_AREA(ce_p2_idle_check);
    CHECK_AREA(ce_p2_prot_check);
    CHECK_AREA(ce_p2_sens_check);
    CHECK_AREA(ce_p2_fuel2_check);
    CHECK_AREA(ce_p2_boost_check);
    CHECK_AREA(ce_p2_log_check);
    CHECK_AREA(ce_p2_misc_check);
    CHECK_AREA(ce_p2_sys_check);
#undef CHECK_AREA
    return 0;
}

/* every area's output channels (b is already zeroed) */
void ce_cfg2_och(const ce_engine *e, unsigned char *b)
{
    ce_p2_knock_och(e, b);
    ce_p2_ign_och(e, b);
    ce_p2_idle_och(e, b);
    ce_p2_prot_och(e, b);
    ce_p2_sens_och(e, b);
    ce_p2_fuel2_och(e, b);
    ce_p2_boost_och(e, b);
    ce_p2_log_och(e, b);
    ce_p2_misc_och(e, b);
    ce_p2_sys_och(e, b);
}

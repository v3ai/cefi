/* ce_kick.h - kick-start cranking for bikes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_central.cpp
 * (handleKickStart, kickStartFire) and controllers/limp_manager.{h,cpp}
 * (KICK_START_MODE_MAX_RPM, the ClearReason::KickStart spark cut) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Below KICK_START_MODE_MAX_RPM the engine spins too slowly for angle-based spark
 * scheduling: at the trigger mark (the primary rising edge) both coils (0 and 1) are
 * charged at once and released one dwell later ("I see the trigger mark, after 3 ms I
 * plan to ignite in both cylinders", rusEFI issue 4569, Ural bikes). Normal spark
 * scheduling is suppressed meanwhile (ce_kick_suppress_spark).
 *
 * A library: the caller owns the pins and the dwell (the current dwell, ignitionState.getDwell()). The
 * tune needs (not on a tune page yet): kickStartCranking, one bit, default off.
 *
 * Deviations from rusEFI: the release is two queue actions (one per coil, same time)
 * instead of one scheduled callback; the coils' charge is returned as a mask for the
 * caller to apply (rusEFI sets the pins itself); a charge while the release of the
 * previous one is still pending only re-charges (as rusEFI, whose scheduler ignores
 * the reschedule). */
#ifndef CE_KICK_H
#define CE_KICK_H

#include "ce_sched.h"

P_BEGIN_DECLS

#define CE_KICK_MAX_RPM 800u              /* KICK_START_MODE_MAX_RPM */

typedef struct ce_kick_cfg {
    p_bool enabled;                       /* kickStartCranking (default off) */
    p_u32 max_rpm;                        /* KICK_START_MODE_MAX_RPM */
} ce_kick_cfg;

typedef struct ce_kick {
    ce_kick_cfg cfg;
    p_bool pending;                       /* a release is scheduled */
    p_u32 fire_t;                         /* when */
} ce_kick;

void ce_kick_defaults(ce_kick_cfg *c);
void ce_kick_init(ce_kick *k, const ce_kick_cfg *c);

/* Forget a pending release. MUST be called whenever the action queue is flushed (engine
   stall, ce_q_init): else the next mark before fire_t charges the coils with no release
   queued. */
void ce_kick_reset(ce_kick *k);

/* LimpManager: normal spark scheduling is cut while kick-start mode is active */
p_bool ce_kick_suppress_spark(const ce_kick_cfg *c, p_u32 rpm);

/* handleKickStart for one primary edge (level after inversion). ign_enabled:
   isIgnitionEnabled; spark_allowed: no ignition cut other than the kick-start one (Lua
   cut, required phase sync, ...); dwell_us: the dwell currently in use (rusEFI getDwell(): the cranking dwell while cranking,
   the dwell table above that), 0 = none valid.
   Queues the release into q and returns the coils to switch on now (bit 0 = coil 0,
   bit 1 = coil 1), 0 if nothing was done. */
unsigned ce_kick_edge(ce_kick *k, ce_queue *q, int level, p_u32 rpm, p_bool ign_enabled,
                      p_bool spark_allowed, p_u32 dwell_us, p_u32 now);

P_END_DECLS

#endif /* CE_KICK_H */

/* ce_ctl.h - small control building blocks (universal C): PID, software PWM, and
 * frequency inputs. All integer. */
#ifndef CE_CTL_H
#define CE_CTL_H

#include "ce_math.h"

P_BEGIN_DECLS

/* ---- PID ----
 * Output in 0.1 % duty. Gains are x1000 "0.1 % per error unit":
 *   P = kp * err / 1000
 *   I += ki * err * dt_s / 1000      (clamped to [lo, hi], so it cannot wind up)
 *   D = kd * d(err)/dt_s / 1000
 * The caller picks the error unit (rpm, 0.1 deg, 0.1 kPa, mV). */
typedef struct ce_pid {
    p_s32 integ;          /* integral, output units x 1000000 */
    p_s32 last_err;
    int init;
} ce_pid;

void  ce_pid_reset(ce_pid *p);
p_s32 ce_pid_run(ce_pid *p, p_s32 kp, p_s32 ki, p_s32 kd, p_s32 err, p_u32 dt_ms,
                 p_s32 lo, p_s32 hi);

/* ---- software PWM ----
 * Up to CE_PWM_N channels, each with its own frequency. The platform calls
 * ce_pwm_run() from a timer interrupt at the time it returned last (or sooner); it
 * gets the level of every channel and the time of the next edge. ce_pwm_set() is
 * called from the main loop with that interrupt masked; a new duty or frequency
 * takes effect at the start of the next period, so no pulse is ever cut short.
 * hz == 0 means a plain on/off output (on when duty >= 50 %). */
#define CE_PWM_N 12

typedef struct ce_pwm_ch {
    p_u32 period, on;     /* us; period 0 = static level */
    p_u32 t0;             /* start of the current period */
    p_u32 new_period, new_on;
    int level, run;
} ce_pwm_ch;

typedef struct ce_pwm {
    ce_pwm_ch c[CE_PWM_N];
} ce_pwm;

void     ce_pwm_init(ce_pwm *p);
void     ce_pwm_set(ce_pwm *p, int ch, p_u32 hz, p_s32 duty10, p_u32 now);
/* returns a bit mask of channel levels; *next = time of the next edge */
p_u32    ce_pwm_run(ce_pwm *p, p_u32 now, p_u32 *next);

/* ---- frequency input ---- */
typedef struct ce_freq {
    p_u32 last;           /* time of the last edge, us */
    p_u32 period;         /* us between the last two edges; 0 = not known */
    p_u32 n;              /* edges seen */
} ce_freq;

/* from the input interrupt, one call per (rising) edge */
void  ce_freq_edge(ce_freq *f, p_u32 now);
/* frequency in 0.01 Hz; 0 if no edge for `timeout_us` or for two periods */
p_u32 ce_freq_hz100(const ce_freq *f, p_u32 now, p_u32 timeout_us);

P_END_DECLS

#endif /* CE_CTL_H */

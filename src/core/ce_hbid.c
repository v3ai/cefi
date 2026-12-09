/* ce_hbid.c - Hellen board-ID decoding (universal C).
 * Translated from rusEFI firmware/config/boards/hellen/hellen_board_id.cpp,
 * hellen_board_id.h and hellen_board_id_resistors.h, and NewtonsMethodSolver from
 * firmware/libfirmware/util/src/rusefi_math.cpp, at 4185dc5, (C) rusEFI contributors,
 * GPL v3. The C++ solver classes become functions; expf/logf become ce_fexp/ce_flog
 * (ce_fmath.c); the pin timing (measureChargingTimes) is platform code. Deviations: a
 * NaN resistor gives index -1 where rusEFI reads rAllValues[-1]; the log of the fixed
 * threshold ratio, logf(0.5f), is the constant it evaluates to. */
#include "ce_hbid.h"
#include "ce_fmath.h"

/* the 16 major values (HELLEN_BOARD_ID_MAJOR_RESISTORS) then the 13 minor ones */
static const float r_all[CE_HB_NMAJOR + CE_HB_NMINOR] = {
    510.0f, 620.0f, 750.0f, 1000.0f, 1200.0f, 1500.0f, 1800.0f, 2200.0f,
    2700.0f, 3300.0f, 3900.0f, 4700.0f, 5600.0f, 6800.0f, 8200.0f, 10000.0f,
    560.0f, 680.0f, 820.0f, 1100.0f, 1200.0f, 2000.0f, 2400.0f, 3000.0f,
    3600.0f, 4300.0f, 5100.0f, 6200.0f, 7500.0f
};

/* the solver's coefficients: exp(k1/x) - exp(k2/x) + exp(k3/x) - 1 */
static float fx(float k1, float k2, float k3, float x)
{
    return ce_fexp(k1 / x) - ce_fexp(k2 / x) + ce_fexp(k3 / x) - 1.0f;
}

static float dfx(float k1, float k2, float k3, float x)
{
    return (-1.0f / (x * x)) * (k1 * ce_fexp(k1 / x) - k2 * ce_fexp(k2 / x) + k3 * ce_fexp(k3 / x));
}

float ce_hb_solve(float tc1, float tc2, float x0, float y, float delta_x, int *ok)
{
    float td = tc1;                  /* the discharge time equals the charge time */
    float ic = -1.0f / y;
    float k1 = ic * td;
    float k2 = ic * (tc1 + td);
    float k3 = ic * (tc1 - tc2);
    float xcur, xnext = x0;
    int n = 20;                      /* NewtonsMethodSolver::solve(x0, deltaX, 20) */

    do {
        if (n == 0) {
            *ok = 0;
            return 0.0f;
        }
        n--;
        xcur = xnext;
        xnext = xcur - fx(k1, k2, k3, xcur) / dfx(k1, k2, k3, xcur);
        /* a NaN never gets below delta_x: it runs out the iterations and fails */
    } while (ce_fabs(xnext - xcur) > delta_x || ce_fisnan(xnext));
    *ok = 1;
    return xnext;
}

float ce_hb_closest(float r, int major_only, int *idx)
{
    int n = major_only ? CE_HB_NMAJOR : CE_HB_NMAJOR + CE_HB_NMINOR;
    int i;
    float min_delta = 1.0e6f;

    *idx = -1;
    for (i = 0; i < n; i++) {
        float delta = ce_fabs(1.0f - (r / r_all[i]));
        if (delta < min_delta) {
            min_delta = delta;
            *idx = i;
        }
    }
    return *idx < 0 ? 0.0f : r_all[*idx];
}

float ce_hb_est_resistance(float tc1_us, float c)
{
    /* rusEFI: Vcc = 3.3 - 0.1, V01 = Vcc * 0.5, log1V01Vcc = logf(1 - V01 / Vcc) = logf(0.5f).
       That is -ln 2, as the float glibc returns for it. */
    const float log1v01vcc = -0.693147182f;
    return -tc1_us / (c * log1v01vcc);
}

float ce_hb_calc(float tc1_us, float tc2_us, float r_est, float c, int major_only,
                 float *r_measured, float *new_c, int *idx)
{
    const float c_est = CE_HB_CAP;
    const float r_internal = 22.0f;  /* the output pin's own resistance */
    const float c_precision = 0.1f;  /* the capacitor is +-10% */
    const float c_min = c_est * (1.0f - c_precision);
    const float c_max = c_est * (1.0f + c_precision);
    int ok;
    float r;

    /* deviation: on a solver failure (criticalError in HellenBoardIdSolver::solve) rusEFI gets
       Rmeasured = 0 and newC = Cmin (clamp of 0) and carries on, then raises a firmware error
       (OBD_PCM_Processor_Fault). cefi stops decoding instead: r_measured = 0, new_c = c (the
       input), idx = -1 (board not detected) on both failure paths, and no engine-stopping
       error. The outputs are always defined so that no caller reads an uninitialised value. */
    *r_measured = 0.0f;
    *new_c = c;
    *idx = -1;
    *r_measured = ce_hb_solve(tc1_us, tc2_us, r_est, c, 1.0f, &ok);
    if (!ok) {
        *r_measured = 0.0f;
        return 0.0f;
    }
    r = ce_hb_closest(*r_measured - r_internal, major_only, idx);
    *new_c = ce_hb_solve(tc1_us, tc2_us, c_min, r + r_internal, 0.01f, &ok);
    if (!ok) {
        *new_c = c;
        *idx = -1;                   /* not "the closest resistor": the decode failed */
        return 0.0f;
    }
    *new_c = ce_fclamp(*new_c, c_min, c_max);
    return r;
}

int ce_hb_board_id(const float tc1_us[2], const float tc2_us[2], float *r, int *idx)
{
    float c = CE_HB_CAP;
    float rr[2];
    int ii[2];
    int i;

    rr[0] = rr[1] = 0.0f;
    ii[0] = ii[1] = 0;
    for (i = 0; i < 2; i++) {
        float r_est = ce_hb_est_resistance(tc1_us[i], c);
        float r_meas, new_c = c;

        if (r_est < 300.0f || r_est > 15000.0f)
            break;                   /* "Unrealistic estimated resistor value" */
        /* the first resistor is matched against the major series only: the capacitance is
           not known exactly yet */
        rr[i] = ce_hb_calc(tc1_us[i], tc2_us[i], r_est, c, i == 0, &r_meas, &new_c, &ii[i]);
        if (rr[i] < 0.5f)
            break;                   /* solver failure: stop decoding */
        c = new_c;
    }
    if (r) {
        r[0] = rr[0];
        r[1] = rr[1];
    }
    if (idx) {
        idx[0] = ii[0];
        idx[1] = ii[1];
    }
    if (rr[0] < 0.5f || rr[1] < 0.5f)
        return -1;
    return ii[0] * 100 + ii[1];
}

/* cdash_scen.h - engine value sets for the dash cross-check (C and C++).
 * Used by tests/test_cdash.c and by the scratch harness that ran rusEFI's own
 * can_dash*.cpp (at 4185dc5) on the same values to produce cdash_golden.h. */
#ifndef CDASH_SCEN_H
#define CDASH_SCEN_H

enum {
    V_RPM, V_CLT, V_IAT, V_MAP, V_BARO, V_TPS, V_PEDAL, V_VSS, V_VBAT, V_FUELT, V_OILT, V_AUXT1,
    V_OILP, V_FPLOW, V_FPINJ, V_LAM1, V_LAM2, V_LAMT, V_FUELLVL, V_EGT1, V_EGT2, V_EGT3, V_EGT4,
    V_ETH, V_GEAR, V_TIMING, V_INJMS, V_INJDUTY, V_STFT, V_KNOCK, V_FUELGPS,
    V_CLTOK, V_VBATOK, V_BAROOK, V_BRAKE, V_CLUTCH, V_LAUNCH, V_LAUNCHSW, V_ACBTN, V_ACON, V_FAN,
    V_FAN2, V_TRIGERR, V_TRIGEV,
    V_N
};
#define CDASH_NSCEN 5
#define CDASH_NPROTO 13           /* CE_NBC_FIAT .. CE_NBC_MS_SIMPLE */
#define CDASH_NCTR 9

static const unsigned cdash_ctr[CDASH_NCTR] = { 0, 1, 2, 3, 4, 10, 20, 40, 200 };

static const float cdash_scen[CDASH_NSCEN][V_N] = {
    /* A: warm, running, boost */
    { 3000.0f, 90.0f, 30.0f, 120.0f, 101.3f, 25.0f, 40.0f, 100.0f, 14.0f, 20.0f, 95.0f, 100.0f,
      300.0f, 350.0f, 5000.0f, 1.0f, 0.9f, 1.0f, 50.0f, 800.0f, 810.0f, 820.0f, 830.0f,
      10.0f, 3.0f, 15.0f, 5.0f, 12.5f, 1.0f, 2.5f, 1.5f,
      1, 1, 1, 1, 0, 1, 0, 1, 1, 1, 0, 3, 2 },
    /* B: cold idle, advance above 360 */
    { 850.0f, 20.0f, 15.0f, 98.0f, 98.0f, 3.0f, 0.0f, 0.0f, 12.2f, 15.0f, 30.0f, 25.0f,
      150.0f, 300.0f, 4000.0f, 1.05f, 1.05f, 1.0f, 10.0f, 300.0f, 310.0f, 320.0f, 330.0f,
      85.0f, 0.0f, 400.0f, 9.0f, 3.0f, 1.05f, 0.5f, 0.2f,
      1, 1, 1, 0, 1, 0, 0, 0, 0, 0, 1, 40, 41 },
    /* C: hot, high rpm, fast, low battery */
    { 7200.0f, 110.0f, 45.0f, 220.0f, 101.0f, 100.0f, 100.0f, 250.0f, 11.5f, 60.0f, 130.0f, 140.0f,
      600.0f, 500.0f, 9000.0f, 0.8f, 0.82f, 0.8f, 95.0f, 950.0f, 960.0f, 970.0f, 980.0f,
      30.0f, 5.0f, 22.0f, 8.0f, 85.0f, 0.95f, 12.0f, 18.0f,
      1, 1, 1, 0, 0, 1, 1, 0, 0, 0, 0, 1000, 4000 },
    /* D: sensors without a value, engine stopped */
    { 0.0f, 0.0f, 0.0f, 105.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    /* E: below zero */
    { 1200.0f, -10.0f, -5.0f, 100.0f, 98.5f, 8.0f, 12.0f, 33.3f, 13.2f, -8.0f, 5.0f, 10.0f,
      200.0f, 320.0f, 4500.0f, 1.0f, 1.0f, 1.0f, 70.0f, 100.0f, 110.0f, 120.0f, 130.0f,
      0.0f, 2.0f, 5.0f, 3.5f, 6.0f, 0.99f, 0.0f, 0.4f,
      1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 7, 9 }
};

#endif

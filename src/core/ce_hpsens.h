/* ce_hpsens.h - the high pressure fuel sensor (SensorType::FuelPressureHigh), the one
 * the HPFP controller regulates and the injector model compensates with (universal C).
 *
 * Three sources, as in rusEFI:
 *   analog  a linear sensor on an ADC channel (engineConfiguration->highPressureFuel):
 *           two points (volts, kPa), output limited to -5 kPa .. the greater point;
 *           the platform low-pass filters the ADC at 100 Hz
 *   SENT    the GM type digital sensor (FuelHighPressureSentType = GM_TYPE) on a SENT
 *           input: two 12-bit signals, averaged, 200 -> 100 kPa, 283 -> 1000 kPa
 *   CAN     the external GDI module's pressure frame (ce_gdi_pressure_rx)
 * Each reading expires after the source's timeout (50 ms; 1000 ms for the CAN frame). */
#ifndef CE_HPSENS_H
#define CE_HPSENS_H

#include "port.h"

P_BEGIN_DECLS

#define CE_HPS_NONE   0
#define CE_HPS_ANALOG 1
#define CE_HPS_SENT_GM 2
#define CE_HPS_CAN    3

/* ce_hpsens_get results */
#define CE_HPS_OK       0
#define CE_HPS_NOSENSOR 1   /* no source configured */
#define CE_HPS_TIMEOUT  2   /* no reading within the timeout */
#define CE_HPS_LOW      3   /* the raw input is below the range (a shorted or open sensor) */
#define CE_HPS_HIGH     4

typedef struct ce_hpsens_cfg {
    int   source;           /* CE_HPS_*: FuelHighPressureSentType, highPressureFuel.hwChannel */
    float v1, value1;       /* highPressureFuel.v1, value1: volts, kPa */
    float v2, value2;       /* highPressureFuel.v2, value2 */
} ce_hpsens_cfg;

typedef struct ce_hpsens {
    int   source;
    float a, b, lo, hi;     /* LinearFunc: out = a * raw + b, limited to lo .. hi */
    float raw;              /* getRaw() */
    int   code;             /* the last conversion: CE_HPS_OK, _LOW or _HIGH */
    float value;
    p_u32 stamp_ms;
    p_u32 timeout_ms;
    int   posted;
} ce_hpsens;

/* initFluidPressure: configure from the tune */
void ce_hpsens_init(ce_hpsens *s, const ce_hpsens_cfg *c);
/* FunctionalSensor::postRawValue: an ADC volts reading (analog), or a SENT average */
void ce_hpsens_post(ce_hpsens *s, float raw, p_u32 now_ms);
/* sentPressureDecode: the two signals of the GM sensor; averaged */
void ce_hpsens_post_sent(ce_hpsens *s, p_u32 sig0, p_u32 sig1, p_u32 now_ms);
/* a pressure from the external module (kPa), as the Lua script's Sensor:set */
void ce_hpsens_post_can(ce_hpsens *s, float kpa, p_u32 now_ms);
/* Sensor::get: CE_HPS_OK and *kpa, or the reason */
int  ce_hpsens_get(const ce_hpsens *s, p_u32 now_ms, float *kpa);

/* SentGmFuelSensor::read: the status nibble and the two signals from the payload nibbles
   (nibbles[0] status, [1..3] sig0 MSB first, [4..6] sig1 LSB first) */
void ce_hpsens_gm_read(const unsigned char nibbles[7], int *stat, int *sig0, int *sig1);
/* SentGmFuelSensor::gm_GetPressure, in 0.001 atm */
long ce_hpsens_gm_pressure(long sig0, long sig1);   /* long: 12-bit signals times 100 overflow a 16-bit int */

P_END_DECLS

#endif /* CE_HPSENS_H */

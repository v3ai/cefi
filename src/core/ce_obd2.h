/* ce_obd2.h - OBD-II over CAN, ISO 15765-4 (universal C): the answers of rusEFI's
 * obd2.cpp (mode 01 current data, the full PID set), and on top of it the diagnostic modes
 * a scan tool also asks for: 03 / 07 stored and pending trouble codes, 04 clear them, 09
 * vehicle information (supported list, VIN, calibration id), with multi-frame answers
 * through ISO-TP (ce_isotp).
 *
 * Translated from rusEFI firmware/controllers/can/obd2.{cpp,h} at 4185dc5,
 * (C) rusEFI contributors, GPL v3. rusEFI answers mode 01 only (its mode 03 / 07 handler is
 * an empty stub); modes 03, 04, 07 and 09 are additions here, following SAE J1979.
 * Deviations in ce_obd2.c.
 *
 * The values come from a ce_obd_in the caller fills (ce_obd2_in_from_engine does it from
 * the engine), so the library does not depend on the engine.
 */
#ifndef CE_OBD2_H
#define CE_OBD2_H

#include "ce_cbus.h"
#include "ce_isotp.h"

P_BEGIN_DECLS

#define CE_OBD_REQUEST    0x7DFu      /* OBD_TEST_REQUEST (functional) */
#define CE_OBD_REQUEST1   0x7E0u      /* physical request to the first ECU (cefi also answers it, as before) */
#define CE_OBD_RESPONSE   0x7E8u      /* OBD_TEST_RESPONSE */

#define CE_OBD_CURRENT_DATA       1   /* OBD_CURRENT_DATA */
#define CE_OBD_STORED_DTC         3   /* OBD_STORED_DIAGNOSTIC_TROUBLE_CODES */
#define CE_OBD_CLEAR_DTC          4
#define CE_OBD_PENDING_DTC        7   /* OBD_PENDING_DIAGNOSTIC_TROUBLE_CODES */
#define CE_OBD_VEHICLE_INFO       9

/* mode 01 PIDs (obd2.h) */
#define CE_PID_SUPPORTED_01_20    0x00
#define CE_PID_MONITOR_STATUS     0x01
#define CE_PID_FUEL_SYSTEM_STATUS 0x03
#define CE_PID_ENGINE_LOAD        0x04
#define CE_PID_COOLANT_TEMP       0x05
#define CE_PID_STFT_BANK1         0x06
#define CE_PID_STFT_BANK2         0x08
#define CE_PID_FUEL_PRESSURE      0x0A
#define CE_PID_INTAKE_MAP         0x0B
#define CE_PID_RPM                0x0C
#define CE_PID_SPEED              0x0D
#define CE_PID_TIMING_ADVANCE     0x0E
#define CE_PID_INTAKE_TEMP        0x0F
#define CE_PID_INTAKE_MAF         0x10
#define CE_PID_THROTTLE           0x11
#define CE_PID_SUPPORTED_21_40    0x20
#define CE_PID_FUEL_AIR_RATIO_1   0x24
#define CE_PID_SUPPORTED_41_60    0x40
#define CE_PID_CONTROL_UNIT_VOLTAGE 0x42
#define CE_PID_ETHANOL            0x52
#define CE_PID_OIL_TEMPERATURE    0x5C
#define CE_PID_FUEL_RATE          0x5E

#define CE_ODB_RPM_MULT   4           /* ODB_RPM_MULT */
#define CE_ODB_TEMP_EXTRA 40          /* ODB_TEMP_EXTRA */
#define CE_ODB_TPS_BYTE_PERCENT 2.55f /* ODB_TPS_BYTE_PERCENT */

#define CE_OBD_NDTC 8                 /* trouble codes held */
#define CE_OBD_VINLEN 17

/* what the answers are made of: the sensor values rusEFI's handleGetDataRequest reads */
typedef struct ce_obd_in {
    float fuel_load;      /* getFuelingLoad(): MAP kPa (speed-density) or TPS % (alpha-N) */
    float clt, iat, oil_temp;      /* deg C (Sensor::getOrZero) */
    float stft1, stft2;            /* stftCorrection[0..1], 1.0 = no trim */
    float map_kpa, rpm, speed_kph, tps, lambda, maf_gps, vbat_v, ethanol_pct;
    float timing_deg;              /* timingAdvance[0], 0 .. 720 as rusEFI keeps it */
    float fuel_gps;                /* fuel consumption, g/s (TripOdometer; 0 without it) */
    p_u32 dtc[CE_OBD_NDTC];        /* trouble codes in the J1979 16 bit form (P0123 = 0x0123) */
    int ndtc;
} ce_obd_in;

struct ce_cfg;
typedef struct ce_obd2 {
    const struct ce_cfg *tune;     /* the VIN is the tune's vinNumber (mode 09 PID 02; empty: not answered), read in place */
    const char *cal_id;            /* mode 09 PID 04: the calibration id, up to 16 characters, NUL terminated (the firmware's version
                                      string); NULL or empty: not answered */
    const ce_obd_in *in;
    ce_cb *cb;
    ce_isotp tp;
    unsigned char txb[64], rxb[16];
    int clear_req;                 /* a scan tool asked to clear the codes: the owner clears, then resets this */
    p_u32 n_req;
} ce_obd2;

void ce_obd2_init(ce_obd2 *o, const struct ce_cfg *c, const char *cal_id);
/* hook up to the bus layer and the values: registers the listeners for the request ids */
int  ce_obd2_attach(ce_obd2 *o, ce_cb *cb, const ce_obd_in *in);
/* handle a frame (the listener calls this); answers go to the bus layer */
void ce_obd2_rx(ce_obd2 *o, int bus, const ce_can_frame *f, p_u32 now_ms);
/* continue a multi-frame answer: call every loop */
void ce_obd2_service(ce_obd2 *o, p_u32 now_ms);

/* mode 01 only, no state: the data bytes of PID `pid` (obdSendValue / obdWriteSupportedPids)
   written to d[0..3]; returns how many (0 = not supported). */
int  ce_obd2_pid(const ce_obd_in *in, int pid, unsigned char *d);
/* obdSendPacket: an 8 byte frame {2 + n, 0x40 + mode, pid, n data bytes MSB first, 0 ...} on 0x7E8 */
void ce_obd2_packet(int mode, int pid, int nbytes, p_u32 value, ce_can_frame *out);

struct ce_engine;
/* fill the values from the engine */
void ce_obd2_in_from_engine(ce_obd_in *in, const struct ce_engine *e);

P_END_DECLS

#endif /* CE_OBD2_H */

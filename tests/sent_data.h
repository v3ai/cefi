/* sent_data.h - rusEFI SENT capture pulses for tests/test_sent.c */
#ifndef SENT_DATA_H
#define SENT_DATA_H
#include "port.h"
extern const p_u16 sent_cap_ford_sent_idle[1500];
extern const p_u16 sent_cap_ford_sent_closed[1500];
extern const p_u16 sent_cap_opel_throttle_idle[1500];
extern const p_u16 sent_cap_opel_throttle_move[1500];
extern const p_u16 sent_cap_SENT_fuel_pressure[1500];
extern const p_u16 sent_cap_vag_04e_906_051[1500];
extern const p_u16 sent_cap_mb_A_000_905_31_01_ambient[1500];
extern const p_u16 sent_cap_mb_A_000_905_31_01_water_ice[1500];
extern const p_u16 sent_cap_mb_A_000_905_31_01_boiling_water[1500];
#endif

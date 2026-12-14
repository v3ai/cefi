/* ce_gps.h - NMEA GPS parser (GPGGA, GPRMC) and the UART line assembler (universal C). */
#ifndef CE_GPS_H
#define CE_GPS_H

#include "port.h"

P_BEGIN_DECLS

#define CE_GPS_MAX_STRING 256               /* GPS_MAX_STRING */

typedef enum {
    CE_NMEA_UNKNOWN = 0x00, CE_NMEA_GPRMC = 0x01, CE_NMEA_GPGGA = 0x02,
    CE_NMEA_CHECKSUM_ERR = 0x80             /* NMEA_CHECKSUM_ERR: returned for a bad message */
} ce_nmea_type;

typedef struct ce_gps_time {                /* efidatetime_t: year is years since 1900. cefi: int for all (rusEFI: a 32-bit year
                                              and bytes); no value of a message differs, two digits each */
    int year, month, day, hour, minute, second;
} ce_gps_time;

typedef struct ce_gps_loc {                 /* loc_t */
    float latitude, longitude, speed, altitude, course;
    ce_gps_time time;
    int type;                               /* ce_nmea_type of the last message */
    int quality, satellites;
    char lat, lon;                          /* 'N'/'S', 'E'/'W' or 0 */
} ce_gps_loc;

/* hooks for the receiver thread: RTC read/write (rtc_helper) */
typedef struct ce_gps_hooks {
    void *ctx;
    void (*get_rtc)(void *ctx, ce_gps_time *t);
    void (*set_rtc)(void *ctx, const ce_gps_time *t);
} ce_gps_hooks;

typedef struct ce_gps {
    ce_gps_loc loc;
    ce_gps_hooks hooks;
    char line[CE_GPS_MAX_STRING + 1];
    int count;
    long messages;                          /* gpsMessageCount */
} ce_gps;

void ce_gps_init(ce_gps *g, const ce_gps_hooks *hooks);
/* nmea_valid_checksum: 0 when the message ("$...*hh", lower case hex) is right, else
 * CE_NMEA_CHECKSUM_ERR. */
int ce_nmea_valid_checksum(const char *message);
/* rusEFI's atoff (efistringutil.cpp) with its quirks: NaN for strings over 99 characters
 * or with an 'n'; the value -311223344 (ATOI_ERROR_CODE) for what safe_atoi rejects. */
float ce_atoff(const char *param);
/* nmea_get_message_type */
int ce_nmea_message_type(const char *message);
/* gps_location: parses one message into `loc`. GPGGA gives decimal degrees, GPRMC leaves
 * latitude and longitude as ddmm.mmmm (as rusEFI does). */
void ce_gps_location(ce_gps_loc *loc, const char *buffer);
/* One received character, as the thread of gps_uart.cpp handles it. Returns 1 when it
 * completed a line and that line was parsed. */
int ce_gps_feed(ce_gps *g, char c);
/* getCurrentSpeed */
float ce_gps_speed(const ce_gps *g);

P_END_DECLS

#endif

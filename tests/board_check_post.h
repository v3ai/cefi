/* board_check_post.h - after a board.h: the optional pins it defines, as list items */
#if defined(PIN_CAM4)
#define PIN_CAMS_ PIN_CAM2, PIN_CAM3, PIN_CAM4,
#elif defined(PIN_CAM3)
#define PIN_CAMS_ PIN_CAM2, PIN_CAM3,
#elif defined(PIN_CAM2)
#define PIN_CAMS_ PIN_CAM2,
#else
#define PIN_CAMS_
#endif
#ifdef PIN_VSS
#define PIN_VSS_ PIN_VSS,
#else
#define PIN_VSS_
#endif
#ifdef PIN_FLEX
#define PIN_FLEX_ PIN_FLEX,
#else
#define PIN_FLEX_
#endif
#ifdef PIN_SW_AC
#define PIN_SW_AC_ PIN_SW_AC,
#else
#define PIN_SW_AC_
#endif
#ifdef PIN_SW_CLU
#define PIN_SW_CLU_ PIN_SW_CLU,
#else
#define PIN_SW_CLU_
#endif
#ifdef PIN_N2O
#define PIN_N2O_ PIN_N2O,
#else
#define PIN_N2O_
#endif
#ifdef PIN_KNOCK
#define PIN_KNOCK_ PIN_KNOCK,
#else
#define PIN_KNOCK_
#endif
#ifdef PIN_PWR_EN
#define PIN_PWR_EN_ PIN_PWR_EN,
#else
#define PIN_PWR_EN_
#endif
#ifdef PIN_DRV_EN
#define PIN_DRV_EN_ PIN_DRV_EN,
#else
#define PIN_DRV_EN_
#endif
#ifdef PIN_LED_RUN
#define PIN_LEDS_ PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR,
#else
#define PIN_LEDS_
#endif
#if defined(BOARD_CAN) && BOARD_CAN
#define PIN_CAN_ PIN_CAN_RX, PIN_CAN_TX,
#else
#define PIN_CAN_
#endif
#if defined(BOARD_SD_SPI) && BOARD_SD_SPI
#define PIN_SD_ PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS,
#else
#define PIN_SD_
#endif
/* a Hellen board's pull-up is in both places, the NTC tables and the sensor layer's bias resistors, also after a year
   preset (BOARD_NTC_PULLUP 0: rusEFI does not force one on the small CAN board; its tables are the 4700 ohm ones) */
#ifdef HELLEN_TUNE
#define BIAS_WANT_ (BOARD_NTC_PULLUP ? BOARD_NTC_PULLUP : 4700)
#define BIAS_CHECK_(c) do { EQ((c)->clt_bias_resistor, BIAS_WANT_); EQ((c)->iat_bias_resistor, BIAS_WANT_); } while (0)
#else
#define BIAS_CHECK_(c) (void)(c)
#endif
/* every output is an MCU pin, except on a board whose smart chips have SPI-only channels
   (board_check_smart.h checks that such a slot is one) */
#ifdef BOARD_SMART_OUTS
#define OUTS_ARE_PINS_ 0
#else
#define OUTS_ARE_PINS_ 1
#endif
/* a board without a car in its factory tune: the board part is all of it (board_cfg.h does the same) */
#ifndef BOARD_TUNE_BOARD
#define BOARD_TUNE_BOARD(c) BOARD_TUNE_DEFAULTS(c)
#endif
/* the pull-up rusEFI's board forces; 0 = none (board_cfg.h does the same) */
#ifndef BOARD_NTC_PULLUP
#define BOARD_NTC_PULLUP 0
#endif
#ifndef BOARD_NTC_VSUP_MV
#define BOARD_NTC_VSUP_MV 5000
#endif
#if BOARD_NTC_VSUP_MV > 5000 || BOARD_NTC_PULLUP > 80000
#error "BOARD_NTC_VSUP_MV must be <= 5000 and BOARD_NTC_PULLUP <= 80000"
#endif

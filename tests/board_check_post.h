/* board_check_post.h - after a board.h: the optional pins it defines, as list items */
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
/* the pins held at a level from reset (board_cfg.h defaults them to none) */
#ifdef BOARD_SAFE_HIGH
#define SAFE_HIGH_ BOARD_SAFE_HIGH
#else
#define SAFE_HIGH_ { PIN_NONE }
#endif
#ifdef PIN_PWR_EN
#define PWR_EN_ PIN_PWR_EN
#else
#define PWR_EN_ PIN_NONE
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

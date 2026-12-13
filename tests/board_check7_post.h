/* board_check7_post.h - after a board.h: its optional pieces, as list items / initialisers
 * for BOARD7_CHECK() in board_check7.h */
/* the optional pieces of a board.h, as list items / initialisers */
#ifdef BOARD_SMART_OUTS
#define B7_SMART BOARD_SMART_OUTS
#else
#define B7_SMART { { 0, 0, 0, 0, 0 } }
#endif
#ifdef BOARD_CHIPS
#define B7_CHIPS BOARD_CHIPS
#else
#define B7_CHIPS { { 0, 0, 0, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, IO0 } }
#endif
#ifdef BOARD_ETBS
#define B7_ETBS BOARD_ETBS
#else
#define B7_ETBS { { PIN_NONE, PIN_NONE, PIN_NONE } }
#endif
#ifdef BOARD_EXTRA_PINS
#define B7_EXTRA BOARD_EXTRA_PINS
#else
#define B7_EXTRA
#endif
#ifdef BOARD_SAFE_HIGH
#define B7_SAFEHI BOARD_SAFE_HIGH
#else
#define B7_SAFEHI { PIN_NONE }
#endif
#ifdef BOARD_INIT_HIGH
#define B7_INITHI BOARD_INIT_HIGH
#else
#define B7_INITHI { PIN_NONE }
#endif
#ifdef PIN_VSS
#define B7_VSS PIN_VSS,
#else
#define B7_VSS
#endif
#ifdef PIN_FLEX
#define B7_FLEX PIN_FLEX,
#else
#define B7_FLEX
#endif
#ifdef PIN_SW_AC
#define B7_SWAC PIN_SW_AC,
#else
#define B7_SWAC
#endif
#ifdef PIN_SW_CLU
#define B7_SWCLU PIN_SW_CLU,
#else
#define B7_SWCLU
#endif
#ifdef PIN_N2O
#define B7_N2O PIN_N2O,
#else
#define B7_N2O
#endif
#ifdef PIN_DRV_EN
#define B7_DRV PIN_DRV_EN,
#else
#define B7_DRV
#endif
#ifdef PIN_PWR_EN
#define B7_PWR PIN_PWR_EN,
#else
#define B7_PWR
#endif
#ifdef PIN_LED_RUN
#define B7_LEDS PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR,
#else
#define B7_LEDS
#endif
#if defined(BOARD_CAN) && BOARD_CAN
#define B7_CANPINS PIN_CAN_RX, PIN_CAN_TX,
#define B7_CAN BOARD_CAN
#define B7_CANRX PIN_CAN_RX
#define B7_CANTX PIN_CAN_TX
#else
#define B7_CANPINS
#define B7_CAN 0
#define B7_CANRX PIN_NONE
#define B7_CANTX PIN_NONE
#endif
#if defined(BOARD_SD_SPI) && BOARD_SD_SPI
#define B7_SDPINS PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS,
#define B7_SD BOARD_SD_SPI
#define B7_SDSCK PIN_SD_SCK
#define B7_SDMISO PIN_SD_MISO
#define B7_SDMOSI PIN_SD_MOSI
#define B7_SDCS PIN_SD_CS
#else
#define B7_SDPINS
#define B7_SD 0
#define B7_SDSCK PIN_NONE
#define B7_SDMISO PIN_NONE
#define B7_SDMOSI PIN_NONE
#define B7_SDCS PIN_NONE
#endif
#ifdef PIN_KNOCK
#define B7_KNOCK PIN_KNOCK
#define B7_KNOCKCH BOARD_KNOCK_CH
#define B7_KNOCKPIN PIN_KNOCK,
#else
#define B7_KNOCK PIN_NONE
#define B7_KNOCKCH 0u
#define B7_KNOCKPIN
#endif

#ifdef BOARD_HELLEN_ID_PINS
#define B7_HID BOARD_HELLEN_ID_PINS
#else
#define B7_HID { PIN_NONE }
#endif

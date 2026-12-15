/* ce_version.h - firmware identity. The tuner matches this signature against the
 * .ini's `signature`, so change it whenever the tune page or output channels change. */
#ifndef CE_VERSION_H
#define CE_VERSION_H

#include "ce_cfg.h"           /* CE_PAGE3_SIZE: the script page's size is the board's */

#define CE_VERSION   "0.4.0"
/* the text before and after the script page's size (tools/mkini -l writes the .ini of a board with another one) */
#define CE_SIGNATURE_A "cefi 0.4.0 p4096+256+2048+1268+"
#define CE_SIGNATURE_B "+26624 och1664"
#define CE_VER_STR_(x) #x
#define CE_VER_STR(x)  CE_VER_STR_(x)
#define CE_SIGNATURE CE_SIGNATURE_A CE_VER_STR(CE_PAGE3_SIZE) CE_SIGNATURE_B

#endif

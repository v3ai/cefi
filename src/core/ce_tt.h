/* ce_tt.h - rusEFI trigger type numbers (trigger_type_e), universal C.
 * Generated from rusEFI firmware/controllers/algo/engine_types.h at 4185dc5, (C) rusEFI
 * contributors, GPL v3. The numbers are rusEFI's, so a rusEFI tune's trigger.type
 * carries over unchanged. */
#ifndef CE_TT_H
#define CE_TT_H

#include "port.h"

#define CE_TT_TOOTHED_WHEEL                   0
#define CE_TT_FORD_ASPIRE                     1
#define CE_TT_DODGE_NEON_1995                 2   /* https://rusefi.com/wiki/index.php?title=Manual:Software:Trigger#Mazda_ */
#define CE_TT_MAZDA_MIATA_NA                  3
#define CE_TT_VVT_FORD_COYOTE                 4
#define CE_TT_GM_7X                           5
#define CE_TT_DAIHATSU_3_CYL                  6
#define CE_TT_MAZDA_SOHC_4                    7   /* "60/2" */
#define CE_TT_TOOTHED_WHEEL_60_2              8
#define CE_TT_TOOTHED_WHEEL_36_1              9
#define CE_TT_MERCEDES_2_SEGMENT             10   /* a single tooth on lazy Hall or VR. See also TT_HALF_MOON */
#define CE_TT_NARROW_SINGLE_TOOTH            11
#define CE_TT_SUBARU_EZ30                    12
#define CE_TT_VVT_MAZDA_SKYACTIV             13   /* cam-based */
#define CE_TT_DODGE_NEON_2003_CAM            14
#define CE_TT_MAZDA_DOHC_1_4                 15   /* * "1+1" - one tooth on primary channel, one tooth on secondary channel */
#define CE_TT_ONE_PLUS_ONE                   16
#define CE_TT_VVT_TOYOTA_3_TOOTH             17   /* just one channel with one perfectly 180 degree tooth with proper relia */
#define CE_TT_HALF_MOON                      18
#define CE_TT_DODGE_RAM                      19   /* keeping for compatibility with M73 PnP harnesses which until 2023 were */
#define CE_TT_60_2_WRONG_POLARITY            20
#define CE_TT_BENELLI_TRE                    21
#define CE_TT_DODGE_STRATUS                  22   /* Subaru but also Mazda RX-8, we suspect that it's VR */
#define CE_TT_36_2_2_2                       23   /* * only the 4 tooth signal, without the 360 signal */
#define CE_TT_NISSAN_SR20VE                  24
#define CE_TT_2JZ_3_34_SIMULATION_ONLY       25
#define CE_TT_ROVER_K                        26   /* GM 24x with 5/10 degree gaps */
#define CE_TT_GM_24x_5                       27
#define CE_TT_HONDA_CBR_600                  28
#define CE_TT_NISSAN_K11                     29   /* todo: we suspect that this one is broken while TT_JEEP_EVD_36_2_2 is p */
#define CE_TT_CHRYSLER_NGC_36_2_2            30   /* skipped 3/1 with cam sensor for testing */
#define CE_TT_3_1_CAM                        31   /* crank-based in case your cam is broken */
#define CE_TT_DODGE_NEON_2003_CRANK          32   /* * this takes care of crank sensor, VVT sensor should be configured sep */
#define CE_TT_MIATA_VVT                      33
#define CE_TT_MITSU_4G63_CAM                 34   /* * a version of NB1 with shifted CAM, useful for VVT testing & developm */
#define CE_TT_MAZDA_MIATA_VVT_TEST           35
#define CE_TT_SUBARU_7_6                     36   /* this one is 6 cylinder, see TT_JEEP_4_cyl for 4 cylinders */
#define CE_TT_JEEP_18_2_2_2                  37
#define CE_TT_12_TOOTH_CRANK                 38
#define CE_TT_FORD_TFI_PIP_6                 39   /* Jeep XJ 2500cc 4 cylinder. See also TT_JEEP_18_2_2_2 for 6 cylinders */
#define CE_TT_JEEP_4_CYL                     40   /* magneti marelli Fiat/Lancia IAW P8 from the 90', 2.0 16 v turbo engine */
#define CE_TT_FIAT_IAW_P8                    41
#define CE_TT_FORD_ST170                     42   /* * cam sensor of Mazda Miata NB2 - the VVT signal shape */
#define CE_TT_VVT_MIATA_NB                   43
#define CE_TT_RENIX_44_2_2                   44   /* * Same as TT_RENIX_44_2_2 but repeated three times, not two. */
#define CE_TT_RENIX_66_2_2_2                 45   /* * Honda K crank shape */
#define CE_TT_HONDA_K_CRANK_12_1             46
#define CE_TT_VVT_BOSCH_QUICK_START          47
#define CE_TT_TOOTHED_WHEEL_36_2             48
#define CE_TT_SUBARU_SVX                     49
#define CE_TT_SUZUKI_K6A                     50   /* todo: remove this trigger once we have https://github.com/rusefi/rusef */
#define CE_TT_VVT_SUBARU_7_WITHOUT_6         51
#define CE_TT_NISSAN_MR18_CAM_VVT            52   /* https://rusefi.com/forum/viewtopic.php?f=5&t=1912 */
#define CE_TT_TRI_TACH                       53
#define CE_TT_GM_60_2_2_2                    54   /* * https://rusefi.com/forum/viewtopic.php?f=5&t=1937 */
#define CE_TT_SKODA_FAVORIT                  55
#define CE_TT_VVT_BARRA_3_PLUS_1             56
#define CE_TT_KAWA_KX450F                    57
#define CE_TT_NISSAN_VQ35                    58
#define CE_TT_VVT_NISSAN_VQ35                59
#define CE_TT_NISSAN_VQ30                    60
#define CE_TT_NISSAN_QR25                    61
#define CE_TT_VVT_MITSUBISHI_3A92            62
#define CE_TT_SUBARU_SVX_CRANK_1             63
#define CE_TT_SUBARU_SVX_CAM_VVT             64
#define CE_TT_FORD_TFI_PIP_8                 65
#define CE_TT_SUZUKI_G13B                    66   /* * Honda K exhaust cam shaft */
#define CE_TT_HONDA_K_CAM_4_1                67
#define CE_TT_NISSAN_MR18_CRANK              68
#define CE_TT_TOOTHED_WHEEL_32_2             69   /* Mitsubishi 4B11 would be this with half moon camshaft */
#define CE_TT_36_2_1                         70   /* Mitsubishi 3 cyl and 6 cyl */
#define CE_TT_36_2_1_1                       71   /* 3-0 */
#define CE_TT_3_TOOTH_CRANK                  72
#define CE_TT_VVT_TOYOTA_4_1                 73   /* GM 24x with 3/12 degree gaps */
#define CE_TT_GM_24x_3                       74   /* Renault F3R */
#define CE_TT_60_2_2_F3R                     75
#define CE_TT_MITSU_4G63_CRANK               76
#define CE_TT_60DEG_TOOTH                    77   /* trigger setup matches 4G15T */
#define CE_TT_VVT_MITSUBISHI_4G69            78
#define CE_TT_VVT_MITSU_6G72                 79
#define CE_TT_6_TOOTH_CRANK                  80
#define CE_TT_DAIHATSU_4_CYL                 81
#define CE_TT_VVT_MAZDA_L                    82
#define CE_TT_DEV                            83
#define CE_TT_NISSAN_HR                      84
#define CE_TT_ARCTIC_CAT                     85
#define CE_TT_NISSAN_HR_CAM_IN               86
#define CE_TT_HONDA_J30A2_24_1_1             87
#define CE_TT_CUSTOM_1                       88
#define CE_TT_CUSTOM_2                       89   /* 53022243AF 6.2 2009-22 Dodge Chrysler Jeep RAM 5.7L 6.2L 6.4L OHV V8 */
#define CE_TT_CHRYSLER_PHASER_v8             90
#define CE_TT_TOYOTA_3_TOOTH_UZ              91   /* See also TT_CHRYSLER_NGC_36_2_2 */
#define CE_TT_JEEP_EVD_36_2_2                92
#define CE_TT_JEEPRENIX_66_2_2_2             93   /* symmetrical crank */
#define CE_TT_SUBARU_7_6_CRANK               94   /* we assume this is NOT ready/NOT working? https://github.com/rusefi/rus */
#define CE_TT_SUZUKI_G16B                    95
#define CE_TT_VIPER_V10_CRANK                96
#define CE_TT_VVT_MITSUBISHI_6G75            97   /* cam-only VVT shape, see VVT_BMW_VANOS_RELUCTOR */
#define CE_TT_BMW_VANOS_RELUCTOR             98   /* GM Gen II LT1 Optispark, low-resolution track only (one cycle per cam  */
#define CE_TT_GM_LT1_OPTISPARK_8             99
#define CE_TT_SUZUKI_36_2_2                 100   /* 36-1-1 crank wheel, repeating every 180 crank degrees. */
#define CE_TT_NISSAN_VK56DE                 101
#define CE_TT_NISSAN_VK56DE_CAM             102
#define CE_TT_CHRYSLER_PHASER_v6            103   /* TL,DR https://github.com/rusefi/rusefi/commit/523805138589585cc8889d6a */
#define CE_TT_UNUSED                        104   /* this is used if we want to iterate over all trigger types */

P_BEGIN_DECLS
/* rusEFI's name of a trigger type ("TT_MAZDA_MIATA_NA"), "" for an unknown number */
const char *ce_tt_name(int type);
P_END_DECLS

#define CE_TT_COUNT 104   /* TT_UNUSED: one past the last real type */

#endif /* CE_TT_H */

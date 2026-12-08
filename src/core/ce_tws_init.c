/* ce_tws_init.c - the trigger shape of a rusEFI trigger type (universal C).
 * Translated from rusEFI TriggerWaveform::initializeTriggerWaveform and customTrigger
 * (firmware/controllers/trigger/decoders/trigger_structure.cpp) at 4185dc5, (C) rusEFI
 * contributors, GPL v3. The case list is generated from rusEFI's switch. */
#include "ce_tws_init.h"
#include "ce_tt.h"
#include "ce_tws_all.h"

void ce_tws_init(ce_tw *s, int type, int triggerOperationMode, int customTotalToothCount,
    int customSkippedToothCount)
{
    s->def_error = P_FALSE;
    switch (type) {
    case CE_TT_TOOTHED_WHEEL:
        ce_tws_initializeSkippedToothTrigger(s, customTotalToothCount, customSkippedToothCount, triggerOperationMode, CE_SE_RISE_ONLY);
        break;
    case CE_TT_MAZDA_MIATA_NA:
        ce_tws_initializeMazdaMiataNaShape(s);
        break;
    case CE_TT_MAZDA_MIATA_VVT_TEST:
        ce_tws_initializeMazdaMiataVVtTestShape(s);
        break;
    case CE_TT_SUZUKI_K6A:
        ce_tws_initializeSuzukiK6A(s);
        break;
    case CE_TT_SUZUKI_G13B:
        ce_tws_initializeSuzukiG13B(s);
        break;
    case CE_TT_SUZUKI_G16B:
        ce_tws_initializeSuzukiG16B(s);
        break;
    case CE_TT_SUZUKI_36_2_2:
        ce_tws_configureSuzuki36_2_2(s);
        break;
    case CE_TT_FORD_TFI_PIP_6:
        ce_tws_configureFordPip6(s);
        break;
    case CE_TT_FORD_TFI_PIP_8:
        ce_tws_configureFordPip8(s);
        break;
    case CE_TT_FORD_ST170:
        ce_tws_configureFordST170(s);
        break;
    case CE_TT_VVT_MIATA_NB:
        ce_tws_initializeMazdaMiataVVtCamShape(s);
        break;
    case CE_TT_RENIX_66_2_2_2:
        ce_tws_initializeRenix66_2_2(s);
        break;
    case CE_TT_RENIX_44_2_2:
        ce_tws_initializeRenix44_2_2(s);
        break;
    case CE_TT_MIATA_VVT:
        ce_tws_initializeMazdaMiataNb2Crank(s);
        break;
    case CE_TT_DODGE_NEON_1995:
        ce_tws_configureNeon1995TriggerWaveformOnlyCrank(s);
        break;
    case CE_TT_DODGE_STRATUS:
        ce_tws_configureDodgeStratusTriggerWaveform(s);
        break;
    case CE_TT_DODGE_NEON_2003_CAM:
        ce_tws_configureNeon2003TriggerWaveformCam(s);
        break;
    case CE_TT_DODGE_NEON_2003_CRANK:
        ce_tws_configureNeon2003TriggerWaveformCrank(s);
        break;
    case CE_TT_FORD_ASPIRE:
        ce_tws_configureFordAspireTriggerWaveform(s);
        break;
    case CE_TT_VVT_NISSAN_VQ35:
        ce_tws_initializeNissanVQvvt(s);
        break;
    case CE_TT_VVT_MITSU_6G72:
        ce_tws_initializeVvt6G72(s);
        break;
    case CE_TT_VVT_MITSUBISHI_3A92:
        ce_tws_initializeVvt3A92(s);
        break;
    case CE_TT_TOYOTA_3_TOOTH_UZ:
        ce_tws_initializeUzCam(s);
        break;
    case CE_TT_VVT_TOYOTA_4_1:
        ce_tws_initializeSkippedToothTrigger(s, 4, 1, triggerOperationMode, CE_SE_RISE_ONLY);
        ce_tw_gap3(s, 0, 1.60f, 2.40f);
        ce_tw_gap3(s, 1, 0.75f, 1.25f);
        break;
    case CE_TT_NISSAN_QR25:
        ce_tws_initializeNissanQR25crank(s);
        break;
    case CE_TT_NISSAN_VK56DE:
        ce_tws_initializeNissanVK56DEcrank(s);
        break;
    case CE_TT_NISSAN_VK56DE_CAM:
        ce_tws_initializeNissanVK56DEcam(s);
        break;
    case CE_TT_NISSAN_VQ30:
        ce_tws_initializeNissanVQ30cam(s);
        break;
    case CE_TT_NISSAN_VQ35:
        ce_tws_initializeNissanVQ35crank(s);
        break;
    case CE_TT_NISSAN_MR18_CRANK:
        ce_tws_initializeNissanMR18crank(s);
        break;
    case CE_TT_NISSAN_MR18_CAM_VVT:
        ce_tws_initializeNissanMRvvt(s);
        break;
    case CE_TT_KAWA_KX450F:
        ce_tws_configureKawaKX450F(s);
        break;
    case CE_TT_SKODA_FAVORIT:
        ce_tws_setSkodaFavorit(s);
        break;
    case CE_TT_GM_60_2_2_2:
        ce_tws_configureGm60_2_2_2(s);
        break;
    case CE_TT_GM_LT1_OPTISPARK_8:
        ce_tws_initializeGmLt1Optispark8(s);
        break;
    case CE_TT_GM_7X:
        ce_tws_configureGmTriggerWaveform(s);
        break;
    case CE_TT_MAZDA_DOHC_1_4:
        ce_tws_configureMazdaProtegeLx(s);
        break;
    case CE_TT_ONE_PLUS_ONE:
        ce_tws_configureOnePlusOne(s);
        break;
    case CE_TT_3_1_CAM:
        ce_tws_configure3_1_cam(s);
        break;
    case CE_TT_MERCEDES_2_SEGMENT:
        ce_tws_setMercedesTwoSegment(s);
        break;
    case CE_TT_HALF_MOON:
        ce_tws_initializeSkippedToothTrigger(s, 1, 0, triggerOperationMode, CE_SE_RISE);
        break;
    case CE_TT_NARROW_SINGLE_TOOTH:
        ce_tws_initializeSkippedToothTrigger(s, 1, 0, triggerOperationMode, CE_SE_RISE_ONLY);
        break;
    case CE_TT_MAZDA_SOHC_4:
        ce_tws_configureMazdaProtegeSOHC(s);
        break;
    case CE_TT_DAIHATSU_3_CYL:
        ce_tws_configureDaihatsu3cyl(s);
        break;
    case CE_TT_DAIHATSU_4_CYL:
        ce_tws_configureDaihatsu4cyl(s);
        break;
    case CE_TT_VVT_TOYOTA_3_TOOTH:
        ce_tws_initializeSkippedToothTrigger(s, 3, 0, triggerOperationMode, CE_SE_RISE_ONLY);
        break;
    case CE_TT_36_2_1_1:
        ce_tws_initialize36_2_1_1(s);
        break;
    case CE_TT_36_2_1:
        ce_tws_initialize36_2_1(s);
        break;
    case CE_TT_TOOTHED_WHEEL_32_2:
        ce_tws_initializeSkippedToothTrigger(s, 32, 2, triggerOperationMode, CE_SE_RISE_ONLY);
        ce_tw_third_gap(s, 1.0f);
        break;
    case CE_TT_TOOTHED_WHEEL_60_2:
        ce_tws_initializeSkippedToothTrigger(s, 60, 2, triggerOperationMode, CE_SE_RISE_ONLY);
        break;
    case CE_TT_TOOTHED_WHEEL_36_2:
        ce_tws_initializeSkippedToothTrigger(s, 36, 2, triggerOperationMode, CE_SE_RISE_ONLY);
        ce_tw_gap3(s, 0, 1.6f, 3.5f);
        ce_tw_gap3(s, 1, 0.7f, 1.3f);
        break;
    case CE_TT_60_2_WRONG_POLARITY:
        ce_tws_setVwConfiguration(s);
        break;
    case CE_TT_TOOTHED_WHEEL_36_1:
        ce_tws_initializeSkippedToothTrigger(s, 36, 1, triggerOperationMode, CE_SE_RISE_ONLY);
        break;
    case CE_TT_VVT_BOSCH_QUICK_START:
        ce_tws_configureQuickStartSenderWheel(s);
        break;
    case CE_TT_VVT_BARRA_3_PLUS_1:
        ce_tws_configureBarra3plus1cam(s);
        break;
    case CE_TT_HONDA_K_CAM_4_1:
        ce_tws_configureHondaK_4_1(s);
        break;
    case CE_TT_HONDA_K_CRANK_12_1:
        ce_tws_configureHondaK_12_1(s);
        break;
    case CE_TT_HONDA_J30A2_24_1_1:
        ce_tws_configureHondaJ30A2_24_1_1(s);
        break;
    case CE_TT_SUBARU_EZ30:
        ce_tws_initializeSubaruEZ30(s);
        break;
    case CE_TT_VVT_MAZDA_SKYACTIV:
        ce_tws_initializeMazdaSkyactivCam(s);
        break;
    case CE_TT_VVT_MAZDA_L:
        ce_tws_initializeMazdaLCam(s);
        break;
    case CE_TT_BENELLI_TRE:
        ce_tws_configureBenelli(s);
        break;
    case CE_TT_MITSU_4G63_CRANK:
        ce_tws_initializeMitsubishi4gSymmetricalCrank(s);
        break;
    case CE_TT_DEV:
    case CE_TT_VVT_FORD_COYOTE:
        ce_tws_configureFordCoyote(s);
        break;
    case CE_TT_60DEG_TOOTH:
        ce_tws_configure60degSingleTooth(s);
        break;
    case CE_TT_60_2_2_F3R:
        ce_tws_initialize60_2_2_Renault_F(s);
        break;
    case CE_TT_VVT_MITSUBISHI_4G69:
        ce_tws_initializeMitsubishi4G69Cam(s);
        break;
    case CE_TT_VVT_MITSUBISHI_6G75:
        ce_tws_initializeMitsubishi6G75Cam(s);
        break;
    case CE_TT_MITSU_4G63_CAM:
        ce_tws_initializeMitsubishi4g63Cam(s);
        break;
    case CE_TT_NISSAN_K11:
        ce_tws_initializeNissanK11(s);
        break;
    case CE_TT_HONDA_CBR_600:
        ce_tws_configureHondaCbr600(s);
        break;
    case CE_TT_CHRYSLER_PHASER_v6:
        ce_tws_configureChryslerPhaserV6(s);
        break;
    case CE_TT_CHRYSLER_PHASER_v8:
        ce_tws_configureChryslerPhaserV8(s);
        break;
    case CE_TT_CHRYSLER_NGC_36_2_2:
        ce_tws_configureChryslerNGC_36_2_2(s);
        break;
    case CE_TT_JEEP_EVD_36_2_2:
        ce_tws_configureJeepEVD_36_2_2(s);
        break;
    case CE_TT_DODGE_RAM:
        ce_tws_initDodgeRam(s);
        break;
    case CE_TT_JEEP_4_CYL:
        ce_tws_initJeep_XJ_4cyl_2500(s);
        break;
    case CE_TT_JEEP_18_2_2_2:
        ce_tws_initJeep18_2_2_2(s);
        break;
    case CE_TT_SUBARU_7_6:
        ce_tws_initializeSubaru7_6(s);
        break;
    case CE_TT_36_2_2_2:
        ce_tws_initialize36_2_2_2(s);
        break;
    case CE_TT_2JZ_3_34_SIMULATION_ONLY:
        ce_tws_initialize2jzGE3_34_simulation_shape(s);
        break;
    case CE_TT_3_TOOTH_CRANK:
        ce_tws_configure3ToothCrank(s);
        break;
    case CE_TT_6_TOOTH_CRANK:
        ce_tws_configure6ToothCrank(s);
        break;
    case CE_TT_12_TOOTH_CRANK:
        ce_tws_configure12ToothCrank(s);
        break;
    case CE_TT_ARCTIC_CAT:
        ce_tws_configureArcticCat(s);
        break;
    case CE_TT_NISSAN_HR_CAM_IN:
        ce_tws_initializeNissanHRvvtIn(s);
        break;
    case CE_TT_NISSAN_HR:
        ce_tws_initializeNissanHRcrank(s);
        break;
    case CE_TT_NISSAN_SR20VE:
        ce_tws_initializeNissanSR20VE_4(s);
        break;
    case CE_TT_ROVER_K:
        ce_tws_initializeRoverK(s);
        break;
    case CE_TT_FIAT_IAW_P8:
        ce_tws_configureFiatIAQ_P8(s);
        break;
    case CE_TT_TRI_TACH:
    case CE_TT_GM_24x_5:
        ce_tws_initGmLS24_5deg(s);
        break;
    case CE_TT_GM_24x_3:
        ce_tws_initGmLS24_3deg(s);
        break;
    case CE_TT_VVT_SUBARU_7_WITHOUT_6:
        ce_tws_initializeSubaruOnly7(s);
        break;
    case CE_TT_SUBARU_SVX:
        ce_tws_initializeSubaru_SVX(s);
        break;
    case CE_TT_SUBARU_SVX_CRANK_1:
        ce_tws_initializeSubaru_SVX(s);
        break;
    case CE_TT_SUBARU_SVX_CAM_VVT:
        ce_tws_initializeSubaru_SVX(s);
        break;
    case CE_TT_JEEPRENIX_66_2_2_2:
        ce_tws_initializeJeepRenix66_2_2(s);
        break;
    case CE_TT_VIPER_V10_CRANK:
    case CE_TT_SUBARU_7_6_CRANK:
        ce_tws_initializeSubaru7_6_crankOnly(s);
        break;
    case CE_TT_BMW_VANOS_RELUCTOR:
        ce_tws_initializeVvtVanosReluctor(s);
        break;
    default:
        /* rusEFI: customTrigger() */
        if (type == CE_TT_CUSTOM_1 || type == CE_TT_CUSTOM_2) {
            ce_tws_initializeSkippedToothTrigger(s, 1, 0, triggerOperationMode, CE_SE_RISE);
            break;
        }
        s->def_error = P_TRUE;          /* not implemented */
        break;
    }
    ce_tw_calc_expected(s);
    s->version++;
    /* rusEFI: wave.checkSwitchTimes(): the last switch exactly at 1, all ascending */
    if (!s->def_error) {
        int i;
        if (s->phase_count == 0 || !(s->switch_time[s->phase_count - 1] >= 1.0f && s->switch_time[s->phase_count - 1] <= 1.0f))
            s->def_error = P_TRUE;
        for (i = 0; i + 1 < s->phase_count; i++)
            if (s->switch_time[i] >= s->switch_time[i + 1])
                s->def_error = P_TRUE;
    }
}

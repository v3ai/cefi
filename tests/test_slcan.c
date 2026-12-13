/* test_slcan.c - the CAN sniffer (ce_slcan), the QC dynamic outputs (ce_qc) and the ECU control
 * packets (ce_cecu).
 * Expected values are rusEFI's: unit_tests/tests/test_slcan.cpp (Slcan.*, SlcanTransmit.*),
 * unit_tests/tests/test_qc_dynamic_outputs.cpp; the ECU control frames are computed by hand
 * from bench_test.cpp (processCanEcuControl), rusEFI has no test for them. */
#include <string.h>
#include "t.h"
#include "ce_slcan.h"
#include "ce_cfg.h"
#include "ce_qc.h"
#include "ce_cecu.h"

static void mix_str(const char *s)
{
    t_mix((const unsigned char *)s, strlen(s));
}

static void mix_frame(const ce_can_frame *f)
{
    t_mix_u32(f->id);
    t_mix_u32((p_u32)((f->ext ? 0x100 : 0) | f->len));
    t_mix(f->d, 8);
}

/* what the sniffer answered to a line, as a string; tx collects the frame to send */
static char answer[CE_SLCAN_RESP + 1];
static ce_slcan_tx txf;

/* the tune the sniffer reads in place; sn_bit sets, sn_get reads canSniffer<bus + 1>_<read, listenOurs, handleInjected> */
static ce_cfg tcfg;

static void sn_bit(int what, int bus, int v)
{
    switch (bus * 3 + what) {
    case 0: CE_SETB(&tcfg, canSniffer1_read, v); break;
    case 1: CE_SETB(&tcfg, canSniffer1_listenOurs, v); break;
    case 2: CE_SETB(&tcfg, canSniffer1_handleInjected, v); break;
    case 3: CE_SETB(&tcfg, canSniffer2_read, v); break;
    case 4: CE_SETB(&tcfg, canSniffer2_listenOurs, v); break;
    case 5: CE_SETB(&tcfg, canSniffer2_handleInjected, v); break;
    case 6: CE_SETB(&tcfg, canSniffer3_read, v); break;
    case 7: CE_SETB(&tcfg, canSniffer3_listenOurs, v); break;
    default: CE_SETB(&tcfg, canSniffer3_handleInjected, v); break;
    }
}

static int sn_get(int what, int bus)
{
    switch (bus * 3 + what) {
    case 0: return CE_B(&tcfg, canSniffer1_read);
    case 1: return CE_B(&tcfg, canSniffer1_listenOurs);
    case 2: return CE_B(&tcfg, canSniffer1_handleInjected);
    case 3: return CE_B(&tcfg, canSniffer2_read);
    case 4: return CE_B(&tcfg, canSniffer2_listenOurs);
    case 5: return CE_B(&tcfg, canSniffer2_handleInjected);
    case 6: return CE_B(&tcfg, canSniffer3_read);
    case 7: return CE_B(&tcfg, canSniffer3_listenOurs);
    default: return CE_B(&tcfg, canSniffer3_handleInjected);
    }
}

static const char *cmd(ce_slcan *s, const ce_cfg *c, const char *line)
{
    int n = ce_slcan_line(s, c, line, answer, &txf);
    answer[n] = '\0';
    mix_str(answer);
    if (txf.pending) {
        t_mix_u32((p_u32)txf.bus);
        mix_frame(&txf.f);
    }
    return answer;
}

#define IS(s, c, line, want) CHECK(strcmp(cmd(s, c, line), want) == 0)

/* Slcan.ChannelPrefixesAndLegacyFormat .. RemoteFramesAndInvalidInput */
static void test_format(void)
{
    static const unsigned char data[2] = { 0xAA, 0xBB };
    static const unsigned char data8[8] = { 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0xFF };
    static const char *expected[3] = { "t1232AABB\r", "&t1232AABB\r", "$t1232AABB\r" };
    char buf[CE_SLCAN_FRAME_BUF];
    int bus;

    for (bus = 0; bus < 3; bus++) {
        EQ(ce_slcan_format(buf, bus, 1, 0x123, 0, 0, 2, data, 0, 0), (int)strlen(expected[bus]));
        CHECK(strcmp(buf, expected[bus]) == 0);
        mix_str(buf);
        ce_slcan_format(buf, bus, 0, 0x123, 0, 0, 2, data, 0, 0);
        CHECK(strcmp(buf, "t1232AABB\r") == 0);
    }
    /* ExtendedMaximumLengthAndTimestamp */
    EQ(ce_slcan_format(buf, 2, 1, 0x1FFFFFFFUL, 1, 0, 8, data8, 1, 0xABCD), CE_SLCAN_FRAME_BUF - 1);
    CHECK(strcmp(buf, "$T1FFFFFFF800112233445566FFABCD\r") == 0);
    mix_str(buf);
    /* RemoteFramesAndInvalidInput */
    ce_slcan_format(buf, 1, 1, 0x123, 0, 1, 8, 0, 1, 0x1234);
    CHECK(strcmp(buf, "&r12381234\r") == 0);
    ce_slcan_format(buf, 2, 1, 0x123, 1, 1, 0, 0, 0, 0);
    CHECK(strcmp(buf, "$R000001230\r") == 0);
    EQ(ce_slcan_format(buf, 3, 1, 0, 0, 1, 0, 0, 0, 0), 0);
    CHECK(strcmp(buf, "") == 0);
    EQ(ce_slcan_format(buf, 0, 1, 0, 0, 1, 9, 0, 0, 0), 0);
    /* NewTunesIncludeBusByDefault */
    {
        ce_cfg_defaults(&tcfg);
        EQ(CE_B(&tcfg, canSnifferIncludeBus), 1);
    }
}

/* the stream interface and the commands that are not transmit */
static void test_session(void)
{
    ce_slcan s;
    ce_can_frame f;
    char buf[CE_SLCAN_FRAME_BUF];
    char resp[CE_SLCAN_RESP + 1];
    const char *p;
    int n;

    ce_cfg_defaults(&tcfg);
    ce_slcan_init(&s, 2);
    /* a frame is not shown with the terminal closed */
    f.id = 0x123; f.ext = 0; f.len = 2; f.d[0] = 0xAA; f.d[1] = 0xBB;
    EQ(ce_slcan_frame(&s, 1, &f, 0, 0, buf), 0);
    /* open needs the bit rate first */
    IS(&s, &tcfg, "O\r", "\a");
    IS(&s, &tcfg, "S9\r", "\a");
    IS(&s, &tcfg, "S/\r", "\a");
    IS(&s, &tcfg, "S6\r", "\r");
    IS(&s, &tcfg, "I\r", "I1\r");
    IS(&s, &tcfg, "Z2\r", "\a");
    IS(&s, &tcfg, "Z1\r", "\r");
    IS(&s, &tcfg, "O\r", "\r");
    IS(&s, &tcfg, "O\r", "\a");                /* already open */
    IS(&s, &tcfg, "S6\r", "\a");               /* the rate cannot change while open */
    IS(&s, &tcfg, "Z0\r", "\a");
    IS(&s, &tcfg, "V\r", "V1220\r");
    IS(&s, &tcfg, "v\r", "V1220\r");
    IS(&s, &tcfg, "N\r", "N1234\r");
    IS(&s, &tcfg, "F\r", "F00\r");
    IS(&s, &tcfg, "U6\r", "\r");
    IS(&s, &tcfg, "X1\r", "\r");
    IS(&s, &tcfg, "P\r", "\a");
    IS(&s, &tcfg, "A\r", "\a");
    IS(&s, &tcfg, "W\r", "\a");
    IS(&s, &tcfg, "Q\r", "");                  /* an unknown command is not answered */
    /* the session keeps the trace format it opened with; I reports it */
    CE_SETB(&tcfg, canSnifferIncludeBus, 0);
    IS(&s, &tcfg, "I\r", "I1\r");
    /* a frame in the trace, with the timestamp (low 16 bits of microseconds) */
    n = ce_slcan_frame(&s, 1, &f, 0, 0x12345678UL, buf);
    EQ(n, 15);
    CHECK(strcmp(buf, "&t1232AABB5678\r") == 0);
    mix_str(buf);
    IS(&s, &tcfg, "C\r", "\r");
    IS(&s, &tcfg, "C\r", "\a");
    IS(&s, &tcfg, "I\r", "I0\r");              /* closed: the configured format */
    /* close forgot the rate and the timestamp setting */
    IS(&s, &tcfg, "O\r", "\a");
    IS(&s, &tcfg, "S4\r", "\r");
    IS(&s, &tcfg, "L\r", "\r");
    n = ce_slcan_frame(&s, 1, &f, 0, 0x12345678UL, buf);
    CHECK(strcmp(buf, "t1232AABB\r") == 0);  /* legacy format, no timestamp */
    IS(&s, &tcfg, "C\r", "\r");
    /* loopback opens like normal */
    IS(&s, &tcfg, "S4\r", "\r");
    IS(&s, &tcfg, "l\r", "\r");
    IS(&s, &tcfg, "C\r", "\r");

    /* the character stream: the line is run at its CR, an empty line does nothing */
    ce_slcan_init(&s, 2);
    p = "S6\r";
    n = 0;
    EQ(ce_slcan_putc(&s, &tcfg, p[0], resp, &txf), 0);
    EQ(ce_slcan_putc(&s, &tcfg, p[1], resp, &txf), 0);
    n = ce_slcan_putc(&s, &tcfg, p[2], resp, &txf);
    EQ(n, 1);
    EQ(resp[0], '\r');
    EQ(ce_slcan_putc(&s, &tcfg, '\r', resp, &txf), 0);
    /* 62 characters without CR: dropped as rusEFI's readLine does, then a new line */
    for (n = 0; n < CE_SLCAN_LINE - 2; n++)
        ce_slcan_putc(&s, &tcfg, 'Q', resp, &txf);
    EQ(ce_slcan_putc(&s, &tcfg, 'V', resp, &txf), 0);
    n = ce_slcan_putc(&s, &tcfg, '\r', resp, &txf);
    EQ(n, 6);
    resp[n] = '\0';
    CHECK(strcmp(resp, "V1220\r") == 0);
    t_mix_u32((p_u32)s.baud);
    /* the line length: 61 characters plus CR run, 62 plus CR do not */
    ce_slcan_init(&s, 2);
    ce_slcan_putc(&s, &tcfg, 'V', resp, &txf);
    for (n = 1; n < CE_SLCAN_LINE - 3; n++)
        ce_slcan_putc(&s, &tcfg, 'X', resp, &txf);
    EQ(n, 61);
    n = ce_slcan_putc(&s, &tcfg, '\r', resp, &txf);
    EQ(n, 6);
    ce_slcan_putc(&s, &tcfg, 'V', resp, &txf);
    for (n = 1; n < CE_SLCAN_LINE - 2; n++)
        ce_slcan_putc(&s, &tcfg, 'X', resp, &txf);
    EQ(n, 62);
    EQ(ce_slcan_putc(&s, &tcfg, '\r', resp, &txf), 0);
    /* a NUL byte does not end the line early: it is stored as DEL; 'V' DEL is still V */
    ce_slcan_init(&s, 2);
    ce_slcan_putc(&s, &tcfg, 'V', resp, &txf);
    EQ(ce_slcan_putc(&s, &tcfg, 0, resp, &txf), 0);
    n = ce_slcan_putc(&s, &tcfg, '\r', resp, &txf);
    EQ(n, 6);
    t_mix_u32((p_u32)n);
    /* NUL first: the line is DEL 'V', which no command accepts (a cut at NUL would be empty) */
    ce_slcan_init(&s, 2);
    EQ(ce_slcan_putc(&s, &tcfg, 0, resp, &txf), 0);
    EQ(ce_slcan_putc(&s, &tcfg, 'V', resp, &txf), 0);
    n = ce_slcan_putc(&s, &tcfg, '\r', resp, &txf);
    t_mix_u32((p_u32)n);
    /* a byte above 127 in the S argument */
    ce_slcan_init(&s, 2);
    ce_slcan_putc(&s, &tcfg, 'S', resp, &txf);
    ce_slcan_putc(&s, &tcfg, 200, resp, &txf);
    ce_slcan_putc(&s, &tcfg, '6', resp, &txf);
    n = ce_slcan_putc(&s, &tcfg, '\r', resp, &txf);
    EQ(n, 1);
    EQ(resp[0], '\a');
    /* extended and remote frames as shown on bus 2 (no timestamp) */
    CE_SETB(&tcfg, canSnifferIncludeBus, 1);
    ce_slcan_init(&s, 2);
    IS(&s, &tcfg, "S6\r", "\r");
    IS(&s, &tcfg, "O\r", "\r");
    f.id = 0x123; f.ext = 1; f.len = 0;
    n = ce_slcan_frame(&s, 2, &f, 1, 0, buf);
    EQ(n, 12);
    CHECK(strcmp(buf, "$R000001230\r") == 0);
    f.ext = 0; f.len = 2;
    n = ce_slcan_frame(&s, 0, &f, 1, 0, buf);
    CHECK(strcmp(buf, "r1232\r") == 0);
    mix_str(buf);
}

/* SlcanTransmit.* */
static void test_transmit(void)
{
    ce_slcan s;
    int bus, k, p;
    static const char *prefixes[3] = { "*", "&", "$" };
    static const char *cmds3[2] = { "t1232aAbB\r", "T1fFfFfFf8001122334455aBfF\r" };
    char line[40];
    static const char *bad[6] = { "t8000\r", "T200000000\r", "t1239\r", "T000001239\r",
                                  "r1230\r", "R000001230\r" };
    static const char *pre[4] = { "", "*", "&", "$" };

    ce_cfg_defaults(&tcfg);
    s.nbuses = 2;                        /* rusEFI's unit test build: EFI_CAN_BUS_COUNT == 2 */
    ce_slcan_init(&s, 2);
    /* PrefixDoesNotBypassClosedOrListenOnlyTerminal: a fresh, never opened sniffer rejects too */
    tcfg.canSnifferTxBus = (p_u8)(1);
    for (p = 0; p < 4; p++) {
        strcpy(line, pre[p]); strcat(line, "t1230\r"); IS(&s, &tcfg, line, "\a"); EQ(txf.pending, 0);
        strcpy(line, pre[p]); strcat(line, "T000001230\r"); IS(&s, &tcfg, line, "\a"); EQ(txf.pending, 0);
    }
    tcfg.canSnifferTxBus = (p_u8)(0);
    IS(&s, &tcfg, "S6\r", "\r");
    IS(&s, &tcfg, "O\r", "\r");

    /* UnprefixedFramesUseConfiguredBus */
    for (bus = 0; bus < 2; bus++) {
        tcfg.canSnifferTxBus = (p_u8)((unsigned char)(1 + bus));
        IS(&s, &tcfg, "t1232aAbB\r", "z\r");
        EQ(txf.pending, 1);
        EQ(txf.bus, bus);
        EQ(txf.f.id, 0x123);
        EQ(txf.f.ext, 0);
        EQ(txf.f.len, 2);
        EQ(txf.f.d[0], 0xAA);
        EQ(txf.f.d[1], 0xBB);
    }
    /* PrefixOverridesConfiguredBusAndAllowsDisabledDefault */
    for (k = 0; k < 3; k++) {
        tcfg.canSnifferTxBus = (p_u8)((unsigned char)(k == 0 ? 0 : k));
        for (bus = 0; bus < 2; bus++) {
            strcpy(line, prefixes[bus]);
            strcat(line, "t7ff0\r");
            IS(&s, &tcfg, line, "z\r");
            EQ(txf.bus, bus);
            EQ(txf.f.id, 0x7ff);
            EQ(txf.f.len, 0);
        }
    }
    /* ExtendedFramesPreserveIdentifierAndAllPayloadBytes */
    {
        static const unsigned char want[8] = { 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0xAB, 0xFF };
        for (bus = 0; bus < 2; bus++) {
            strcpy(line, prefixes[bus]);
            strcat(line, "T1fFfFfFf8001122334455aBfF\r");
            IS(&s, &tcfg, line, "Z\r");
            EQ(txf.bus, bus);
            EQ(txf.f.id, 0x1fffffffUL);
            EQ(txf.f.ext, 1);
            EQ(txf.f.len, 8);
            EQ(memcmp(txf.f.d, want, 8), 0);
        }
    }
    /* PrefixOnlySelectsBusForOneCommand */
    tcfg.canSnifferTxBus = (p_u8)(2);
    IS(&s, &tcfg, "*T012345670\r", "Z\r");
    EQ(txf.bus, 0);
    EQ(txf.f.id, 0x01234567UL);
    IS(&s, &tcfg, "T076543210\r", "Z\r");
    EQ(txf.bus, 1);
    EQ(txf.f.id, 0x07654321UL);
    EQ(txf.f.ext, 1);
    /* UnprefixedFramesRequireConfiguredBus: none, and a bus the ECU does not have */
    tcfg.canSnifferTxBus = (p_u8)(0);
    IS(&s, &tcfg, "t1230\r", "\a"); EQ(txf.pending, 0);
    IS(&s, &tcfg, "T000001230\r", "\a"); EQ(txf.pending, 0);
    tcfg.canSnifferTxBus = (p_u8)(4);                        /* EFI_CAN_BUS_COUNT + 2 */
    IS(&s, &tcfg, "t1230\r", "\a"); EQ(txf.pending, 0);
    IS(&s, &tcfg, "T000001230\r", "\a"); EQ(txf.pending, 0);
    /* PrefixDoesNotBypassClosedOrListenOnlyTerminal */
    tcfg.canSnifferTxBus = (p_u8)(1);
    IS(&s, &tcfg, "C\r", "\r");
    for (p = 0; p < 4; p++) {
        strcpy(line, pre[p]); strcat(line, "t1230\r"); IS(&s, &tcfg, line, "\a"); EQ(txf.pending, 0);
        strcpy(line, pre[p]); strcat(line, "T000001230\r"); IS(&s, &tcfg, line, "\a"); EQ(txf.pending, 0);
    }
    IS(&s, &tcfg, "S6\r", "\r");
    IS(&s, &tcfg, "L\r", "\r");
    for (p = 0; p < 4; p++) {
        strcpy(line, pre[p]); strcat(line, "t1230\r"); IS(&s, &tcfg, line, "\a"); EQ(txf.pending, 0);
        strcpy(line, pre[p]); strcat(line, "T000001230\r"); IS(&s, &tcfg, line, "\a"); EQ(txf.pending, 0);
    }
    IS(&s, &tcfg, "C\r", "\r");
    IS(&s, &tcfg, "S6\r", "\r");
    IS(&s, &tcfg, "O\r", "\r");
    IS(&s, &tcfg, "C\r", "\r");
    for (p = 0; p < 4; p++) {
        strcpy(line, pre[p]); strcat(line, "t1230\r"); IS(&s, &tcfg, line, "\a"); EQ(txf.pending, 0);
        strcpy(line, pre[p]); strcat(line, "T000001230\r"); IS(&s, &tcfg, line, "\a"); EQ(txf.pending, 0);
    }
    /* InvalidIdentifiersLengthsAndRemoteFramesAreRejected */
    IS(&s, &tcfg, "S6\r", "\r");
    IS(&s, &tcfg, "O\r", "\r");
    for (p = 0; p < 4; p++) {
        for (k = 0; k < 6; k++) {
            strcpy(line, pre[p]);
            strcat(line, bad[k]);
            IS(&s, &tcfg, line, "\a");
            EQ(txf.pending, 0);
        }
    }
    /* deviations from rusEFI: the third bus on a two bus ECU is refused with a bell (rusEFI:
       criticalError), a short or non-hex frame is refused (rusEFI reads stale bytes) */
    s.nbuses = 2;
    IS(&s, &tcfg, "$t1230\r", "\a"); EQ(txf.pending, 0);
    IS(&s, &tcfg, "$T000001230\r", "\a"); EQ(txf.pending, 0);
    tcfg.canSnifferTxBus = (p_u8)(3);
    IS(&s, &tcfg, "t1230\r", "\a"); EQ(txf.pending, 0);
    tcfg.canSnifferTxBus = (p_u8)(1);
    IS(&s, &tcfg, "t12\r", "\a"); EQ(txf.pending, 0);
    IS(&s, &tcfg, "t1232AA\r", "\a"); EQ(txf.pending, 0);
    IS(&s, &tcfg, "t12G2AABB\r", "\a"); EQ(txf.pending, 0);
    IS(&s, &tcfg, "t1232AAXB\r", "\a"); EQ(txf.pending, 0);
    IS(&s, &tcfg, "t1232AABB\r", "z\r");
    /* cefi-only extension (not in rusEFI): three buses, the '$' prefix and CAN3 */
    s.nbuses = 3;
    for (bus = 0; bus < 3; bus++) {
        tcfg.canSnifferTxBus = (p_u8)((unsigned char)(1 + bus));
        for (k = 0; k < 2; k++) {
            IS(&s, &tcfg, cmds3[k], k == 0 ? "z\r" : "Z\r");
            EQ(txf.pending, 1);
            EQ(txf.bus, bus);
            strcpy(line, prefixes[bus]);
            strcat(line, cmds3[k]);
            IS(&s, &tcfg, line, k == 0 ? "z\r" : "Z\r");
            EQ(txf.bus, bus);
        }
    }
    s.nbuses = 2;
    /* cefi-only: a non-ASCII byte spoils the line; ce_slcan_idle drops a partial line */
    ce_slcan_init(&s, 2);
    EQ(ce_slcan_putc(&s, &tcfg, 'S', answer, &txf), 0);
    EQ(ce_slcan_putc(&s, &tcfg, 200, answer, &txf), 0);
    EQ(ce_slcan_putc(&s, &tcfg, '\r', answer, &txf), 1);
    EQ(answer[0], '\a');
    EQ(ce_slcan_putc(&s, &tcfg, 'S', answer, &txf), 0);
    ce_slcan_idle(&s);
    EQ(ce_slcan_putc(&s, &tcfg, 'S', answer, &txf), 0);
    EQ(ce_slcan_putc(&s, &tcfg, '6', answer, &txf), 0);
    EQ(ce_slcan_putc(&s, &tcfg, '\r', answer, &txf), 1);
    EQ(answer[0], '\r');
    /* which frames the platform shows */
    ce_cfg_defaults(&tcfg);
    EQ(sn_get(1, 0), 1); EQ(sn_get(1, 1), 1); EQ(sn_get(1, 2), 1);
    EQ(sn_get(0, 0), 0); EQ(sn_get(0, 1), 0); EQ(sn_get(0, 2), 0);
    EQ(ce_slcan_wants(&s, &tcfg, 0, 1), 1);               /* rusEFI default: our own frames are shown */
    s.nbuses = 3;
    sn_bit(0, 1, 1);
    sn_bit(1, 0, 0); sn_bit(1, 1, 0);
    sn_bit(1, 2, 1);
    EQ(ce_slcan_wants(&s, &tcfg, 1, 0), 1);
    EQ(ce_slcan_wants(&s, &tcfg, 1, 1), 0);
    EQ(ce_slcan_wants(&s, &tcfg, 2, 1), 1);
    EQ(ce_slcan_wants(&s, &tcfg, 3, 1), 0);
    s.nbuses = 2;
    EQ(ce_slcan_wants(&s, &tcfg, 2, 1), 0);               /* beyond nbuses */
}

/* QcDynamicOutputsTest.* */
static void test_qc(void)
{
    static const int hard[3] = { 101, 102, 103 };
    ce_qc q;
    int i;

    ce_qc_init(&q);
    /* hardCodedByDefault */
    EQ(ce_qc_active(&q), 0);
    EQ(ce_qc_meta_count(&q, 3), 3);
    EQ(ce_qc_meta_low_side(&q, 2), 2);
    EQ(ce_qc_meta_pin(&q, hard, 3, 1), 102);
    EQ(ce_qc_meta_pin(&q, hard, 3, 3), -1);
    EQ(ce_qc_set_low_side(&q, 1), 0);
    /* dynamicReplacesHardCoded */
    EQ(ce_qc_add(&q, 205), 1);
    EQ(ce_qc_active(&q), 1);
    EQ(ce_qc_meta_count(&q, 3), 1);
    EQ(ce_qc_meta_pin(&q, hard, 3, 0), 205);
    EQ(ce_qc_meta_low_side(&q, 2), 1);
    EQ(ce_qc_add(&q, 206), 1);
    EQ(ce_qc_meta_low_side(&q, 2), 2);
    EQ(ce_qc_set_low_side(&q, 1), 1);
    EQ(ce_qc_meta_count(&q, 3), 2);
    EQ(ce_qc_meta_low_side(&q, 2), 1);
    EQ(ce_qc_set_low_side(&q, 3), 0);
    EQ(ce_qc_set_low_side(&q, -1), 0);
    EQ(ce_qc_meta_low_side(&q, 2), 1);
    ce_qc_reset(&q);
    EQ(ce_qc_meta_count(&q, 3), 3);
    EQ(ce_qc_meta_low_side(&q, 2), 2);
    EQ(ce_qc_meta_pin(&q, hard, 3, 2), 103);
    /* upToEightOutputs */
    for (i = 0; i < CE_QC_MAX; i++)
        EQ(ce_qc_add(&q, 300 + i), 1);
    EQ(ce_qc_add(&q, 999), 0);
    EQ(ce_qc_meta_count(&q, 3), CE_QC_MAX);
    EQ(ce_qc_meta_pin(&q, hard, 3, 7), 307);
    EQ(ce_qc_meta_pin(&q, hard, 3, 8), -1);
    t_mix_u32((p_u32)q.count);
}

static float get_value(void *user, p_u32 hash)
{
    (void)user;
    return hash == 0x12345678UL ? 550.0f : -1.5f;
}

static int last_sub, last_idx, calls;

static void user_control(void *user, unsigned sub, unsigned idx)
{
    (void)user;
    last_sub = (int)sub;
    last_idx = (int)idx;
    calls++;
}

static void mk(ce_can_frame *f, p_u32 id, int ext, int len, int b0, int b1, int b2, int b3,
               int b4, int b5)
{
    f->id = id;
    f->ext = ext;
    f->len = len;
    f->d[0] = (unsigned char)b0;
    f->d[1] = (unsigned char)b1;
    f->d[2] = (unsigned char)b2;
    f->d[3] = (unsigned char)b3;
    f->d[4] = (unsigned char)b4;
    f->d[5] = (unsigned char)b5;
    f->d[6] = 0;
    f->d[7] = 0;
}

/* processCanEcuControl, frames by hand from bench_test.cpp */
static void test_ecu(void)
{
    ce_cecu_ops ops;
    ce_can_frame f, r;
    static ce_cb cb;
    ce_cb_frame o;

    ops.user_control = user_control;
    ops.get_value = get_value;
    ops.user = 0;
    ops.image_kind = 1;
    ops.image_size = 0x00012345UL;

    /* user control: 0x77000C 0x66 0x00 sub(2 LE) idx(2 LE): start/stop engine 0x14 / 9 */
    mk(&f, 0x77000CUL, 1, 8, 0x66, 0, 0x14, 0x00, 0x09, 0x00);
    EQ(ce_cecu_rx(&f, &ops, &r), 0);
    EQ(calls, 1);
    EQ(last_sub, 0x14);
    EQ(last_idx, 9);
    mk(&f, 0x77000CUL, 1, 8, 0x66, 0, 0x01, 0x02, 0x03, 0x04);
    EQ(ce_cecu_rx(&f, &ops, &r), 0);
    EQ(last_sub, 0x0201);
    EQ(last_idx, 0x0403);
    /* wrong header, standard id, short frame: ignored */
    mk(&f, 0x77000CUL, 1, 8, 0x65, 0, 0x14, 0, 9, 0);
    EQ(ce_cecu_rx(&f, &ops, &r), 0);
    mk(&f, 0x77000CUL, 0, 8, 0x66, 0, 0x14, 0, 9, 0);
    EQ(ce_cecu_rx(&f, &ops, &r), 0);
    mk(&f, 0x77000CUL, 1, 4, 0x66, 0, 0x14, 0, 9, 0);
    EQ(ce_cecu_rx(&f, &ops, &r), 0);
    EQ(calls, 2);

    /* calibration request: the hash back with the value */
    mk(&f, 0x770012UL, 1, 6, 0x66, 0, 0x78, 0x56, 0x34, 0x12);
    EQ(ce_cecu_rx(&f, &ops, &r), 1);
    EQ(r.id, 0x770010UL);
    EQ(r.ext, 1);
    EQ(r.len, 8);
    EQ(r.d[0], 0x78);
    EQ(r.d[1], 0x56);
    EQ(r.d[2], 0x34);
    EQ(r.d[3], 0x12);
    /* 550.0f = 0x44098000 */
    EQ(r.d[4], 0x00);
    EQ(r.d[5], 0x80);
    EQ(r.d[6], 0x09);
    EQ(r.d[7], 0x44);
    mix_frame(&r);
    mk(&f, 0x770012UL, 1, 6, 0x66, 0, 0x01, 0, 0, 0);
    EQ(ce_cecu_rx(&f, &ops, &r), 1);
    /* -1.5f = 0xBFC00000 */
    EQ(r.d[4], 0x00);
    EQ(r.d[5], 0x00);
    EQ(r.d[6], 0xC0);
    EQ(r.d[7], 0xBF);
    mix_frame(&r);
    ops.get_value = 0;                        /* no value lookup: no answer, as without EFI_LUA_LOOKUP */
    EQ(ce_cecu_rx(&f, &ops, &r), 0);
    ops.get_value = get_value;

    /* set calibration: accepted, nothing happens */
    mk(&f, 0x770011UL, 1, 8, 0x66, 0, 1, 2, 3, 4);
    EQ(ce_cecu_rx(&f, &ops, &r), 0);

    /* dash alive: the image info */
    mk(&f, 0x77000FUL, 1, 8, 0x66, 0, 0, 0, 0, 0);
    EQ(ce_cecu_rx(&f, &ops, &r), 1);
    EQ(r.id, 0x770016UL);
    EQ(r.d[0], 1);
    EQ(r.d[1], 0);
    EQ(r.d[4], 0x45);
    EQ(r.d[5], 0x23);
    EQ(r.d[6], 0x01);
    EQ(r.d[7], 0x00);
    mix_frame(&r);
    ops.image_kind = 0;                       /* no embedded ini: msg[0] stays 0 */
    EQ(ce_cecu_rx(&f, &ops, &r), 1);
    EQ(r.d[0], 0);
    EQ(r.d[4], 0);
    EQ(ce_cecu_rx(&f, 0, &r), 1);
    /* not ours */
    mk(&f, 0x770002UL, 1, 8, 0x66, 4, 0, 0, 0, 0);
    EQ(ce_cecu_rx(&f, &ops, &r), 0);

    /* on the bus: the answer goes to bus 0 in the bench category */

    ce_cb_init(&cb, 2);
    mk(&f, 0x77000FUL, 1, 8, 0x66, 0, 0, 0, 0, 0);
    EQ(ce_cecu_dispatch(&cb, &ops, &f), 1);
    EQ(cb.qn[0], 1);
    ce_cb_pop(&cb, 0, &o);
    EQ(o.cat, CE_CB_CAT_BENCH);
    EQ(o.f.id, 0x770016UL);
    mk(&f, 0x77000CUL, 1, 8, 0x66, 0, 1, 0, 2, 0);
    EQ(ce_cecu_dispatch(&cb, &ops, &f), 0);
    mk(&f, 0x770012UL, 1, 6, 0x66, 0, 0x01, 0, 0, 0);
    EQ(ce_cecu_dispatch(&cb, &ops, &f), 1);
    EQ(cb.qn[0], 1);
    ce_cb_pop(&cb, 0, &o);
    EQ(o.f.id, 0x770010UL);
    EQ(o.f.d[7], 0xBF);
}

void test_slcan(void)
{
    test_format();
    test_session();
    test_transmit();
    test_qc();
    test_ecu();
}

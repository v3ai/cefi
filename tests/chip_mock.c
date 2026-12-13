/* chip_mock.c - see chip_mock.h */
#include "chip_mock.h"

static int m_xfer(void *ctx, p_u16 tx)
{
    mock *m = (mock *)ctx;

    if (m->busy)
        m->overlap++;
    if (m->n < MOCK_LOG) {
        m->tx[m->n] = tx;
        m->isr[m->n] = 0;
    }
    m->reply = m->chip(m->self, tx);
    if (m->n < MOCK_LOG)
        m->rx[m->n] = m->reply;
    m->n++;
    m->busy = 1;
    m->left = m->latency;
    return 0;
}

static int m_done(void *ctx, p_u16 *rx)
{
    mock *m = (mock *)ctx;

    if (!m->busy)
        return 0;
    if (m->left > 0) {
        m->left--;
        return 0;
    }
    m->busy = 0;
    *rx = m->reply;
    return 1;
}

static int m_frame_isr(void *ctx, p_u16 tx, p_u16 *rx)
{
    mock *m = (mock *)ctx;

    if (m->isr_fail)
        return -3;
    if (m->busy)
        m->overlap++;
    if (m->n < MOCK_LOG) {
        m->tx[m->n] = tx;
        m->isr[m->n] = 1;
    }
    *rx = m->chip(m->self, tx);
    if (m->n < MOCK_LOG)
        m->rx[m->n] = *rx;
    m->n++;
    return 0;
}

static void m_pin(void *ctx, unsigned which, int level)
{
    mock *m = (mock *)ctx;

    if (m->npins < MOCK_PINS) {
        m->pins[m->npins].which = which;
        m->pins[m->npins].level = level;
        m->pins[m->npins].at_frame = m->n;
        m->npins++;
    }
    if (which < 20)
        m->pin_level[which] = level;
}

static void m_lock(void *ctx, int begin)
{
    mock *m = (mock *)ctx;

    m->lock_depth += begin ? 1 : -1;
    if (begin)
        m->lock_cnt++;
}

static void m_burst(void *ctx, int begin)
{
    mock *m = (mock *)ctx;

    m->burst_depth += begin ? 1 : -1;
    if (m->burst_depth > m->burst_max)
        m->burst_max = m->burst_depth;
}

static void m_wd_arm(void *ctx, p_u32 ticks)
{
    mock *m = (mock *)ctx;

    m->wd_on = 1;
    m->wd_ticks = ticks;
    m->wd_arms++;
}

static void m_wd_stop(void *ctx)
{
    mock *m = (mock *)ctx;

    m->wd_on = 0;
    m->wd_stops++;
}

static int m_wd_active(void *ctx)
{
    return ((mock *)ctx)->wd_on;
}

static p_u32 m_wd_left(void *ctx)
{
    return ((mock *)ctx)->wd_left_v;
}

void mock_init(mock *m, mock_chip_fn chip, void *self)
{
    unsigned i;

    m->n = 0;
    m->chip = chip;
    m->self = self;
    m->busy = 0;
    m->reply = 0;
    m->latency = 0;
    m->left = 0;
    m->overlap = 0;
    m->isr_fail = 0;
    m->npins = 0;
    for (i = 0; i < 20; i++)
        m->pin_level[i] = 0;
    m->wd_on = 0;
    m->wd_ticks = 0;
    m->wd_left_v = 0xffffffffUL;
    m->wd_arms = 0;
    m->wd_stops = 0;
    m->burst_depth = 0;
    m->burst_max = 0;
    m->hw.ctx = m;
    m->hw.xfer = m_xfer;
    m->hw.done = m_done;
    m->hw.pin = m_pin;
    m->hw.lock = m_lock;
    m->lock_depth = 0;
    m->lock_cnt = 0;
    m->hw.frame_isr = m_frame_isr;
    m->hw.burst = m_burst;
    m->hw.wd_arm = m_wd_arm;
    m->hw.wd_stop = m_wd_stop;
    m->hw.wd_active = m_wd_active;
    m->hw.wd_left = m_wd_left;
}

unsigned mock_pin_count(const mock *m, unsigned which)
{
    unsigned i, k = 0;

    for (i = 0; i < m->npins; i++)
        if (m->pins[i].which == which)
            k++;
    return k;
}

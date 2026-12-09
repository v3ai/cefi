/* ce_qc.c - the HW QC output list built at run time (universal C). See ce_qc.h.
 * Translated from rusEFI firmware/controllers/can/qc_dynamic_outputs.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "ce_qc.h"

void ce_qc_init(ce_qc *q)
{
    int i;
    for (i = 0; i < CE_QC_MAX; i++)
        q->pins[i] = 0;
    q->count = 0;
    q->low_side = -1;
    q->active = 0;
}

int ce_qc_active(const ce_qc *q)
{
    return q->active;
}

int ce_qc_count(const ce_qc *q)
{
    return q->count;
}

int ce_qc_low_side(const ce_qc *q)
{
    if (q->low_side < 0 || q->low_side > q->count)
        return q->count;
    return q->low_side;
}

int ce_qc_add(ce_qc *q, int pin)
{
    if (q->count >= CE_QC_MAX)
        return 0;
    q->pins[q->count] = pin;
    q->count++;
    q->active = 1;
    return 1;
}

int ce_qc_set_low_side(ce_qc *q, int count)
{
    if (count < 0 || count > q->count)
        return 0;
    q->low_side = count;
    return 1;
}

void ce_qc_reset(ce_qc *q)
{
    q->active = 0;
    q->count = 0;
    q->low_side = -1;
}

int ce_qc_meta_count(const ce_qc *q, int hard_count)
{
    return q->active ? ce_qc_count(q) : hard_count;
}

int ce_qc_meta_low_side(const ce_qc *q, int hard_low_side)
{
    return q->active ? ce_qc_low_side(q) : hard_low_side;
}

int ce_qc_meta_pin(const ce_qc *q, const int *hard_pins, int hard_count, int i)
{
    if (i < 0)
        return -1;
    if (q->active)
        return i < q->count ? q->pins[i] : -1;
    if (hard_pins == 0 || i >= hard_count)
        return -1;
    return hard_pins[i];
}

/* ce_ion.c - Saab Combustion Detection Module (ion sense) pulse counting (universal C).
 * Translated from rusEFI firmware/hw_layer/cdm_ion_sense.cpp (CdmState) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "ce_ion.h"

void ce_ion_init(ce_ion *s)
{
    s->total_events = 0;
    s->accumulating_at = 0;          /* rusEFI's constructor body overrides the -1 initializer */
    s->accumulating_value = 0;
    s->current_value = 0;
    s->current_value_at = -1;
}

void ce_ion_apply(ce_ion *s, p_s32 revolution)
{
    if (revolution > s->accumulating_at) {
        s->current_value = s->accumulating_value;
        s->current_value_at = s->accumulating_at;
    }
}

p_s32 ce_ion_value(ce_ion *s, p_s32 revolution)
{
    ce_ion_apply(s, revolution);
    if (s->current_value_at < 2147483647L && revolution == s->current_value_at + 1)
        return s->current_value;     /* the total of the previous engine cycle */
    return 0;                        /* the previous engine cycle had no knock events */
}

void ce_ion_signal(ce_ion *s, p_s32 revolution)
{
    /* cefi: the ISR of rusEFI does this before onNewSignal. The counters saturate: a signed
       increment past 2^31 - 1 is undefined in C (rusEFI's int wraps on its target) */
    if (s->total_events < 2147483647L)
        s->total_events++;
    if (s->accumulating_at == revolution) {
        if (s->accumulating_value < 2147483647L)
            s->accumulating_value++;
    } else {
        ce_ion_apply(s, revolution);
        /* start a new accumulation */
        s->accumulating_at = revolution;
        s->accumulating_value = 1;
    }
}

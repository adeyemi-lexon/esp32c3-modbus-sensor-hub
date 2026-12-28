/* flow.c - see flow.h */
#include "flow.h"

void flow_init(flow_t *f, uint16_t kfactor_x10, uint32_t volume_l10, uint32_t now_ms)
{
    f->kfactor_x10 = kfactor_x10 ? kfactor_x10 : 4500;
    f->volume_l10 = volume_l10;
    f->residual = 0;
    f->rate_lpm100 = 0;
    f->saved_l10 = volume_l10;
    f->saved_ms = now_ms;
}

void flow_update(flow_t *f, uint32_t pulses, uint32_t dt_ms)
{
    /* volume: 0.1 L = kfactor_x10 / 100 pulses -> work in pulses x 100 to keep the remainder */
    uint64_t acc = (uint64_t)pulses * 100u + f->residual;
    f->volume_l10 += (uint32_t)(acc / f->kfactor_x10);
    f->residual = (uint32_t)(acc % f->kfactor_x10);

    /* rate: L/min x 100 = pulses * 10 / kfactor_x10 * 60000 / dt_ms * 100 */
    if (dt_ms == 0)
        return;
    uint64_t r = (uint64_t)pulses * 60000000u / ((uint64_t)f->kfactor_x10 * dt_ms);
    f->rate_lpm100 = (r > 0xFFFFu) ? 0xFFFFu : (uint16_t)r;
}

void flow_set_kfactor(flow_t *f, uint16_t kfactor_x10)
{
    if (kfactor_x10 == 0)
        return;
    f->kfactor_x10 = kfactor_x10;
    f->residual = 0;            /* a partial 0.1 L under the old factor is dropped */
}

void flow_reset_volume(flow_t *f)
{
    f->volume_l10 = 0;
    f->residual = 0;
}

int flow_should_save(const flow_t *f, uint32_t now_ms)
{
    if (f->volume_l10 == f->saved_l10)
        return 0;
    if (f->volume_l10 < f->saved_l10)           /* counter was reset */
        return 1;
    if (f->volume_l10 - f->saved_l10 >= FLOW_SAVE_STEP_L10)
        return 1;
    return (uint32_t)(now_ms - f->saved_ms) >= FLOW_SAVE_MAX_AGE_MS;
}

void flow_mark_saved(flow_t *f, uint32_t now_ms)
{
    f->saved_l10 = f->volume_l10;
    f->saved_ms = now_ms;
}

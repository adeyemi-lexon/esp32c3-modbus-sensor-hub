/*
 * flow.h - Hall-effect flow sensor maths (YF-G1, pulses per liter = K-factor).
 * Portable C: pulses are counted in an ISR on the device and handed in here.
 */
#ifndef FLOW_H
#define FLOW_H

#include <stdint.h>

#define FLOW_SAVE_STEP_L10      100u            /* save the total every 10.0 L ... */
#define FLOW_SAVE_MAX_AGE_MS    (10u * 60u * 1000u)   /* ... or every 10 min if it changed */

typedef struct {
    uint16_t kfactor_x10;       /* pulses per liter x 10 (4500 = 450.0 pulses/L) */
    uint32_t volume_l10;        /* cumulative volume, liters x 10 */
    uint32_t residual;          /* remainder of pulses x 100 not yet a full 0.1 L */
    uint16_t rate_lpm100;       /* instantaneous flow, L/min x 100 */
    uint32_t saved_l10;         /* volume last written to flash */
    uint32_t saved_ms;          /* time of that write */
} flow_t;

void     flow_init(flow_t *f, uint16_t kfactor_x10, uint32_t volume_l10, uint32_t now_ms);
/* pulses counted during the last dt_ms milliseconds */
void     flow_update(flow_t *f, uint32_t pulses, uint32_t dt_ms);
void     flow_set_kfactor(flow_t *f, uint16_t kfactor_x10);
void     flow_reset_volume(flow_t *f);
/* 1 when the total should be written to flash now (limits flash wear) */
int      flow_should_save(const flow_t *f, uint32_t now_ms);
void     flow_mark_saved(flow_t *f, uint32_t now_ms);

#endif

#include "bcm_app.h"

void bcm_init(bcm_t *b)
{
    uint8_t i;
    b->head = 0u; b->turn = 0u; b->haz = 0u; b->lamp_cmd = 0u; b->inited = 0u;
    for (i = 0u; i < 4u; i++) { b->prev[i] = 0u; b->last_ms[i] = 0u; }
}

/* 1 on an accepted press edge (released -> pressed, more than BCM_DEBOUNCE_MS since the last one) */
static uint8_t press_edge(bcm_t *b, uint8_t idx, uint8_t pressed, uint32_t now)
{
    uint8_t edge = 0u;
    pressed = pressed ? 1u : 0u;
    if (pressed && !b->prev[idx] && ((int32_t)(now - b->last_ms[idx]) > (int32_t)BCM_DEBOUNCE_MS)) {
        edge = 1u;
        b->last_ms[idx] = now;
    }
    b->prev[idx] = pressed;
    return edge;
}

uint8_t bcm_step(bcm_t *b, const bcm_in_t *in, uint32_t now_ms)
{
    uint8_t e_head, e_l, e_r, e_haz, hazard_active, c;

    if (!b->inited) {                       /* a button already held at start is not a press */
        uint8_t i;
        b->prev[0] = in->btn_head ? 1u : 0u;
        b->prev[1] = in->btn_turn_l ? 1u : 0u;
        b->prev[2] = in->btn_turn_r ? 1u : 0u;
        b->prev[3] = in->btn_haz ? 1u : 0u;
        for (i = 0u; i < 4u; i++) { b->last_ms[i] = now_ms - (BCM_DEBOUNCE_MS + 1u); }
        b->inited = 1u;
    }

    e_head = press_edge(b, 0u, in->btn_head,   now_ms);
    e_l    = press_edge(b, 1u, in->btn_turn_l, now_ms);
    e_r    = press_edge(b, 2u, in->btn_turn_r, now_ms);
    e_haz  = press_edge(b, 3u, in->btn_haz,    now_ms);

    if (e_head) { b->head ^= 1u; }
    if (e_haz)  { b->haz  ^= 1u; }

    hazard_active = (b->haz || in->ess_active) ? 1u : 0u;
    if (!hazard_active) {
        if (e_l) { b->turn = (b->turn == 1u) ? 0u : 1u; }
        if (e_r) { b->turn = (b->turn == 2u) ? 0u : 2u; }
    }

    c = b->head ? BCM_LAMP_HEAD : 0u;
    if (hazard_active)        { c |= (BCM_LAMP_LEFT | BCM_LAMP_RIGHT); }
    else if (b->turn == 1u)   { c |= BCM_LAMP_LEFT; }
    else if (b->turn == 2u)   { c |= BCM_LAMP_RIGHT; }
    b->lamp_cmd = c;
    return c;
}

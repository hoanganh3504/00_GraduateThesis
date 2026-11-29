/* BCM application logic: buttons -> lamp command. Pure C99, no HAL, PC-testable.
   Call bcm_step() periodically (10 ms recommended). */
#ifndef BCM_APP_H
#define BCM_APP_H

#include <stdint.h>

/* lamp command bits, same layout as LIN frame 0x10 data byte */
#define BCM_LAMP_HEAD   (1u << 0)
#define BCM_LAMP_LEFT   (1u << 1)
#define BCM_LAMP_RIGHT  (1u << 2)

#define BCM_DEBOUNCE_MS 50u

typedef struct {
    uint8_t btn_head;     /* 1 = pressed (caller converts active-low pins) */
    uint8_t btn_turn_l;
    uint8_t btn_turn_r;
    uint8_t btn_haz;
    uint8_t ess_active;   /* 1 = emergency stop signal request, forces hazard */
} bcm_in_t;

typedef struct {
    /* state, readable in a debugger */
    uint8_t  head;        /* headlamp on */
    uint8_t  turn;        /* 0 = none, 1 = left, 2 = right */
    uint8_t  haz;         /* hazard switch on */
    uint8_t  lamp_cmd;    /* last computed command */
    /* internals */
    uint8_t  prev[4];     /* previous pressed state: head, left, right, haz */
    uint32_t last_ms[4];  /* time of last accepted press per button */
    uint8_t  inited;
} bcm_t;

void    bcm_init(bcm_t *b);
/* Returns the lamp command (BCM_LAMP_* bits). Hazard (switch or ESS) has priority:
   turn buttons are ignored while it is active, and the previous turn selection
   resumes when it ends. */
uint8_t bcm_step(bcm_t *b, const bcm_in_t *in, uint32_t now_ms);

#endif

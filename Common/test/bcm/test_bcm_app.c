/* PC unit tests for bcm_app.
   Build (from Common/test/bcm): gcc -std=c99 -Wall -Wextra -Werror -I../../../Node2_Gateway/Core/Inc test_bcm_app.c ../../../Node2_Gateway/Core/Src/bcm_app.c */
#include <stdio.h>
#include <string.h>
#include "bcm_app.h"

static int g_fail = 0, g_n = 0;
#define CHECK(c) do { g_n++; if (!(c)) { g_fail++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static bcm_t b; static bcm_in_t in; static uint32_t now;

static void reset(void) { bcm_init(&b); memset(&in, 0, sizeof in); now = 1000u; bcm_step(&b, &in, now); }
static uint8_t run(uint32_t ms) { uint8_t c = 0; uint32_t end = now + ms; while (now < end) { now += 10u; c = bcm_step(&b, &in, now); } return c; }
/* press and release one button, 100 ms each */
static uint8_t tap(uint8_t *btn) { uint8_t c; *btn = 1u; run(100); *btn = 0u; c = run(100); return c; }

int main(void)
{
    uint8_t c;

    reset(); CHECK(run(100) == 0u);
    reset(); CHECK(tap(&in.btn_head) == BCM_LAMP_HEAD); CHECK(tap(&in.btn_head) == 0u);

    /* turn: toggle, mutual exclusion */
    reset(); CHECK(tap(&in.btn_turn_l) == BCM_LAMP_LEFT);
    CHECK(tap(&in.btn_turn_r) == BCM_LAMP_RIGHT);          /* right replaces left */
    CHECK(tap(&in.btn_turn_r) == 0u);                       /* same button again cancels */
    CHECK(tap(&in.btn_turn_l) == BCM_LAMP_LEFT);
    CHECK(tap(&in.btn_turn_l) == 0u);

    /* headlamp is independent of turn */
    reset(); tap(&in.btn_head); CHECK(tap(&in.btn_turn_l) == (BCM_LAMP_HEAD | BCM_LAMP_LEFT));

    /* hazard on/off */
    reset(); CHECK(tap(&in.btn_haz) == (BCM_LAMP_LEFT | BCM_LAMP_RIGHT)); CHECK(tap(&in.btn_haz) == 0u);

    /* the reported bug: turn right during hazard must NOT change the lamps */
    reset(); tap(&in.btn_haz);
    CHECK(tap(&in.btn_turn_r) == (BCM_LAMP_LEFT | BCM_LAMP_RIGHT));
    CHECK(tap(&in.btn_turn_l) == (BCM_LAMP_LEFT | BCM_LAMP_RIGHT));
    CHECK(tap(&in.btn_haz) == 0u);                          /* hazard off, ignored turn presses did not stick */

    /* turn selected before hazard resumes after hazard */
    reset(); tap(&in.btn_turn_l); tap(&in.btn_haz);
    CHECK(b.lamp_cmd == (BCM_LAMP_LEFT | BCM_LAMP_RIGHT));
    CHECK(tap(&in.btn_haz) == BCM_LAMP_LEFT);

    /* hazard + headlamp */
    reset(); tap(&in.btn_head); CHECK(tap(&in.btn_haz) == (BCM_LAMP_HEAD | BCM_LAMP_LEFT | BCM_LAMP_RIGHT));

    /* ESS forces hazard, turn ignored, releases cleanly */
    reset(); tap(&in.btn_turn_r);
    in.ess_active = 1u; CHECK(run(20) == (BCM_LAMP_LEFT | BCM_LAMP_RIGHT));
    CHECK(tap(&in.btn_turn_l) == (BCM_LAMP_LEFT | BCM_LAMP_RIGHT));
    in.ess_active = 0u; CHECK(run(20) == BCM_LAMP_RIGHT);   /* previous selection (right) resumes */

    /* ESS together with hazard switch: switch state survives ESS end */
    reset(); tap(&in.btn_haz); in.ess_active = 1u; run(20); in.ess_active = 0u;
    CHECK(run(20) == (BCM_LAMP_LEFT | BCM_LAMP_RIGHT));

    /* debounce: contact bounce inside 50 ms counts as one press */
    reset();
    in.btn_head = 1u; bcm_step(&b, &in, now += 10u);
    in.btn_head = 0u; bcm_step(&b, &in, now += 10u);
    in.btn_head = 1u; bcm_step(&b, &in, now += 10u);
    in.btn_head = 0u; c = run(100);
    CHECK(c == BCM_LAMP_HEAD);

    /* a button held at start-up is not a press; holding does not retrigger */
    bcm_init(&b); memset(&in, 0, sizeof in); in.btn_head = 1u; now = 5000u;
    CHECK(bcm_step(&b, &in, now) == 0u); CHECK(run(500) == 0u);
    in.btn_head = 0u; run(100); CHECK(tap(&in.btn_head) == BCM_LAMP_HEAD);
    in.btn_turn_l = 1u; c = run(1000); CHECK(c == (BCM_LAMP_HEAD | BCM_LAMP_LEFT)); /* held: one toggle only */

    /* tick counter wrap-around */
    bcm_init(&b); memset(&in, 0, sizeof in); now = 0xFFFFFF00u; bcm_step(&b, &in, now);
    CHECK(tap(&in.btn_head) == BCM_LAMP_HEAD);              /* crosses 0xFFFFFFFF -> 0 */
    CHECK(tap(&in.btn_head) == 0u);

    printf("%d checks, %d failed\n", g_n, g_fail);
    return g_fail ? 1 : 0;
}

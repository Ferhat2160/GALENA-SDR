/* Encoder decode (stock table) and button debounce/long-press. */
#include "encoder.h"
#include <stdio.h>
static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL " __VA_ARGS__); printf("\n"); fails++; } } while (0)
static void turn(encoder_t *e, int detents)
{
    static const uint8_t CW[4] = { 0, 2, 3, 1 };            /* B (PC1/PC3) leads: positive in the stock table */
    static int pos;
    for (int k = 0; k < (detents > 0 ? detents : -detents) * ENC_COUNTS_PER_DETENT; ++k) {
        pos = (pos + (detents > 0 ? 1 : 3)) % 4;
        enc_edge(e, CW[pos]);
    }
}
int main(void)
{
    encoder_t e; enc_init(&e, 0, false);
    turn(&e, 3);  int d1 = enc_take_detents(&e);
    turn(&e, -5); int d2 = enc_take_detents(&e);
    CHECK(d1 == 3 && d2 == -5, "direction/detents %d %d", d1, d2);
    /* contact bounce: A toggles back and forth -> must net to zero */
    enc_init(&e, 0, false);
    for (int i = 0; i < 7; ++i) { enc_edge(&e, 1); enc_edge(&e, 0); }
    CHECK(enc_take_detents(&e) == 0 && e.residue == 0, "bounce not cancelled (residue %d)", (int)e.residue);
    /* half detent stays as residue, completes later */
    enc_init(&e, 0, false);
    enc_edge(&e, 2); enc_edge(&e, 3);
    int h = enc_take_detents(&e);
    enc_edge(&e, 1); enc_edge(&e, 0);
    int h2 = enc_take_detents(&e);
    CHECK(h == 0 && h2 == 1, "half-detent handling %d %d", h, h2);
    enc_init(&e, 0, true); turn(&e, 2);
    CHECK(enc_take_detents(&e) == -2, "reverse flag");

    /* filter: a lost edge (A and B change together) is counted as 2 steps in the last direction */
    enc_init(&e, 0, false);
    e.filter = 1;
    enc_edge(&e, 2); enc_edge(&e, 3);                 /* forward: 0 -> 2 -> 3 */
    enc_edge(&e, 0);                                  /* 3 -> 0: the edge through 1 was lost */
    CHECK(e.count == 4, "lost edge recovered (count %d)", (int)e.count);
    enc_init(&e, 0, false); e.filter = 0;
    enc_edge(&e, 2); enc_edge(&e, 3); enc_edge(&e, 0);
    CHECK(e.count == 2, "filter off: the jump is ignored, as stock (count %d)", (int)e.count);
    /* chatter guard: one detent back right after a detent is dropped, a real reversal later is not */
    enc_init(&e, 0, false); e.filter = 1;
    turn(&e, 2); CHECK(enc_take_detents_f(&e, 1000) == 2, "forward detents");
    turn(&e, -1); CHECK(enc_take_detents_f(&e, 1040) == 0, "lone reverse detent within 80 ms dropped");
    turn(&e, -1); CHECK(enc_take_detents_f(&e, 1200) == -1, "reverse after the window is real");
    turn(&e, -3); CHECK(enc_take_detents_f(&e, 1210) == -3, "same direction is never filtered");
    enc_init(&e, 0, false); e.filter = 0;
    turn(&e, 2); enc_take_detents_f(&e, 1000); turn(&e, -1);
    CHECK(enc_take_detents_f(&e, 1010) == -1, "filter off: no guard");

    button_t b = {0}; int ev_short = 0, ev_long = 0;
    uint32_t t = 0;
    /* 10 ms of bounce, 200 ms press, release */
    for (; t < 10; ++t) { btn_event_t v = btn_update(&b, t & 1, t); ev_short += v == BTN_SHORT; }
    for (; t < 210; ++t) { btn_event_t v = btn_update(&b, 1, t); ev_short += v == BTN_SHORT; ev_long += v == BTN_LONG; }
    for (; t < 300; ++t) { btn_event_t v = btn_update(&b, 0, t); ev_short += v == BTN_SHORT; ev_long += v == BTN_LONG; }
    CHECK(ev_short == 1 && ev_long == 0, "short press: %d short %d long", ev_short, ev_long);
    ev_short = ev_long = 0;
    for (; t < 1600; ++t) { btn_event_t v = btn_update(&b, 1, t); ev_short += v == BTN_SHORT; ev_long += v == BTN_LONG; }
    for (; t < 1700; ++t) { btn_event_t v = btn_update(&b, 0, t); ev_short += v == BTN_SHORT; ev_long += v == BTN_LONG; }
    CHECK(ev_short == 0 && ev_long == 1, "long press: %d short %d long", ev_short, ev_long);
    /* glitch shorter than debounce ignored */
    ev_short = 0;
    for (; t < 1720; ++t) { btn_event_t v = btn_update(&b, t < 1705, t); ev_short += v == BTN_SHORT; }
    CHECK(ev_short == 0, "5 ms glitch produced a press");
    /* knob ladder thresholds (stock 0x08009748) */
    {
        const struct { uint16_t v; int code; } K[] = {
            { 65535, 0 }, { 50000, 0 }, { 41001, 0 }, { 41000, 1 }, { 37000, 1 }, { 36999, 0 },
            { 23001, 0 }, { 23000, 2 }, { 20000, 2 }, { 19999, 0 }, { 19001, 0 }, { 19000, 3 },
            { 10000, 3 }, { 9999, 0 }, { 0, 0 },
        };
        for (unsigned i = 0; i < sizeof K / sizeof K[0]; ++i)
            CHECK(knob_code(K[i].v) == K[i].code, "knob_code(%u) = %d, want %d", K[i].v, knob_code(K[i].v), K[i].code);
    }
    printf(fails ? "FAILED\n" : "PASSED (encoder + button)\n");
    return fails;
}

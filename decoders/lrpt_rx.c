/* lrpt_rx.c — see lrpt_rx.h */
#include "lrpt_rx.h"
#include <math.h>
#include <string.h>

typedef struct { lrpt_rx_t *r; } vcb_t;

static void on_vcdu(const uint8_t *v, void *u)
{
    lrpt_rx_t *r = u;
    if (!r->have_frames || r->since_frame > 20u * LRPT_RX_FS) {
        if (r->have_frames) r->pass++;
        lrpt_img_reset(&r->img);
        r->img.last_row = -1;
    }
    r->have_frames = 1;
    r->since_frame = 0;
    lrpt_img_vcdu(&r->img, v);
}

void lrpt_rx_init(lrpt_rx_t *r, const lrpt_img_cbs_t *cbs, void *user, int oqpsk)
{
    memset(r, 0, sizeof *r);
    lrpt_demod_init(&r->demod, LRPT_RX_FS, 72000.0f, oqpsk);
    lrpt_fec_init(&r->fec);
    lrpt_img_init(&r->img, cbs, user);
    r->auto_pair = 1;
}

void lrpt_rx_push_iq(lrpt_rx_t *r, const int16_t *iq, int nframes)
{
    while (nframes > 0) {
        int n = nframes > 2048 ? 2048 : nframes;
        int w = lrpt_demod_push(&r->demod, iq, n, r->sym, (int)sizeof r->sym);
        lrpt_fec_push(&r->fec, r->sym, w, on_vcdu, r);
        lrpt_demod_set_tracking(&r->demod, lrpt_fec_locked(&r->fec));
        iq += 2 * n;
        nframes -= n;
        r->since_frame += (uint32_t)n;
        r->since_toggle += (uint32_t)n;
        if (lrpt_fec_locked(&r->fec)) r->since_toggle = 0;
        else if (r->auto_pair && r->demod.oqpsk && r->since_toggle > 3u * LRPT_RX_FS) {
            r->demod.q_lead ^= 1;                         /* no sync for 3 s: try the other rail pairing */
            r->since_toggle = 0;
        }
    }
}

void lrpt_rx_status(const lrpt_rx_t *r, lrpt_rx_status_t *s)
{
    s->locked = lrpt_fec_locked(&r->fec);
    s->frames_ok = r->fec.frames_ok;
    s->frames_bad = r->fec.frames_bad;
    s->packets = r->img.packets;
    s->mcus = r->img.mcus;
    s->pass = r->pass;
    s->row = r->img.last_row;
    s->offset_hz = (int)lrintf(lrpt_demod_offset_hz(&r->demod));
    s->ber_permille = r->fec.ber_permille;
    s->sig_snr_x10 = r->demod.est_snr > 1.0f ? (int)lrintf(100.0f * log10f(r->demod.est_snr)) : 0;
    s->q_lead = r->demod.q_lead;
}

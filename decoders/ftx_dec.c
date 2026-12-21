/* ftx_dec.c — see ftx_dec.h. LLR extraction follows ft8_lib decode.c (MIT,
 * kgoba) with an extra amplitude metric; LDPC is ft8_lib's bp_decode. */
#include "ftx_dec.h"

#include <ft8/crc.h>

#include <math.h>
#include <string.h>

/* linear amplitude for a waterfall byte: 10^((x/2 - 120)/20) */
static float s_amp_lut[256];
static bool s_lut_ok;

static void lut_init(void)
{
    if (s_lut_ok) return;
    for (int i = 0; i < 256; ++i) s_amp_lut[i] = powf(10.0f, (i * 0.5f - 120.0f) / 20.0f);
    s_lut_ok = true;
}

static inline float max2(float a, float b) { return a >= b ? a : b; }
static inline float max4(float a, float b, float c, float d) { return max2(max2(a, b), max2(c, d)); }

static inline float cell(const uint8_t *p, ftxd_metric_t m)
{
    return m == FTXD_METRIC_AMP ? s_amp_lut[*p] : WF_ELEM_MAG(*p);
}

static void ft8_sym(const uint8_t *p, ftxd_metric_t m, float *l)
{
    float s[8];
    for (int j = 0; j < 8; ++j) s[j] = cell(p + kFT8_Gray_map[j], m);
    l[0] = max4(s[4], s[5], s[6], s[7]) - max4(s[0], s[1], s[2], s[3]);
    l[1] = max4(s[2], s[3], s[6], s[7]) - max4(s[0], s[1], s[4], s[5]);
    l[2] = max4(s[1], s[3], s[5], s[7]) - max4(s[0], s[2], s[4], s[6]);
}

static void ft4_sym(const uint8_t *p, ftxd_metric_t m, float *l)
{
    float s[4];
    for (int j = 0; j < 4; ++j) s[j] = cell(p + kFT4_Gray_map[j], m);
    l[0] = max2(s[2], s[3]) - max2(s[0], s[1]);
    l[1] = max2(s[1], s[3]) - max2(s[0], s[2]);
}

void ftxd_llr(const ftx_waterfall_t *wf, const ftx_candidate_t *c, ftxd_metric_t metric, float llr[FTX_LDPC_N])
{
    lut_init();
    int off = ((c->time_offset * wf->time_osr + c->time_sub) * wf->freq_osr + c->freq_sub) * wf->num_bins + c->freq_offset;
    const uint8_t *mag = wf->mag + off;
    const bool ft4 = wf->protocol == FTX_PROTOCOL_FT4;
    const int nd = ft4 ? FT4_ND : FT8_ND, bps = ft4 ? 2 : 3;
    for (int k = 0; k < nd; ++k) {
        int sym = ft4 ? k + (k < 29 ? 5 : (k < 58 ? 9 : 13)) : k + (k < 29 ? 7 : 14);
        int block = c->time_offset + sym;
        float *l = llr + bps * k;
        if (block < 0 || block >= wf->num_blocks) { for (int b = 0; b < bps; ++b) l[b] = 0; continue; }
        if (ft4) ft4_sym(mag + sym * wf->block_stride, metric, l);
        else     ft8_sym(mag + sym * wf->block_stride, metric, l);
    }
    ftxd_normalize(llr);
}

float g_ftxd_var = 24.0f;
void ftxd_normalize(float llr[FTX_LDPC_N])
{
    float s = 0, s2 = 0;
    for (int i = 0; i < FTX_LDPC_N; ++i) { s += llr[i]; s2 += llr[i] * llr[i]; }
    float var = (s2 - s * s / FTX_LDPC_N) / FTX_LDPC_N;
    float k = var > 0 ? sqrtf(g_ftxd_var / var) : 0.0f;
    for (int i = 0; i < FTX_LDPC_N; ++i) llr[i] *= k;
}

/* ---- belief propagation: ft8_lib bp_decode (MIT) + WSJT-X early stopping ---- */
static float fast_tanh(float x)
{
    if (x < -4.97f) return -1.0f;
    if (x > 4.97f) return 1.0f;
    float x2 = x * x;
    return x * (945.0f + x2 * (105.0f + x2)) / (945.0f + x2 * (420.0f + x2 * 15.0f));
}
static float fast_atanh(float x)
{
    float x2 = x * x;
    return x * (945.0f + x2 * (-735.0f + x2 * 64.0f)) / (945.0f + x2 * (-1050.0f + x2 * 225.0f));
}
static int parity_errors(const uint8_t *cw)
{
    int e = 0;
    for (int m = 0; m < FTX_LDPC_M; ++m) {
        uint8_t x = 0;
        for (int i = 0; i < kFTX_LDPC_Num_rows[m]; ++i) x ^= cw[kFTX_LDPC_Nm[m][i] - 1];
        e += x;
    }
    return e;
}

/* Edge maps: check m, position k <-> variable n, slot j (kFTX_LDPC_Mn[n][j] == m) */
static uint8_t s_edge_n[FTX_LDPC_M][7], s_edge_j[FTX_LDPC_M][7];
static bool s_edges_ok;
static void edges_init(void)
{
    if (s_edges_ok) return;
    for (int m = 0; m < FTX_LDPC_M; ++m)
        for (int k = 0; k < kFTX_LDPC_Num_rows[m]; ++k) {
            int n = kFTX_LDPC_Nm[m][k] - 1;
            s_edge_n[m][k] = (uint8_t)n;
            for (int j = 0; j < 3; ++j) if (kFTX_LDPC_Mn[n][j] - 1 == m) s_edge_j[m][k] = (uint8_t)j;
        }
    s_edges_ok = true;
}

/* Belief propagation as ft8_lib bp_decode (same messages and tanh/atanh
 * approximations), restructured: variable totals once per iteration, and the
 * extrinsic check products from prefix/suffix products. Returns unsatisfied
 * checks (0 = codeword in cw). */
static int bp(const float *llr, int max_iters, uint8_t *cw)
{
    float tov[FTX_LDPC_N][3];
    float tot[FTX_LDPC_N];
    edges_init();
    memset(tov, 0, sizeof tov);
    int min_err = FTX_LDPC_M, last = 0, nstall = 0;
    for (int iter = 0; iter < max_iters; ++iter) {
        for (int n = 0; n < FTX_LDPC_N; ++n) {
            tot[n] = llr[n] + tov[n][0] + tov[n][1] + tov[n][2];
            cw[n] = tot[n] > 0;
        }
        int err = parity_errors(cw);
        if (err < min_err) min_err = err;
        if (err == 0) return 0;
        /* WSJT-X bpdecode174_91: give up when the parity errors stop falling */
        if (iter > 0) {
            nstall = (err < last) ? 0 : nstall + 1;
            if (nstall >= 5 && iter >= 10 && err > 15) return min_err;
        }
        last = err;
        for (int m = 0; m < FTX_LDPC_M; ++m) {
            const int nr = kFTX_LDPC_Num_rows[m];
            float toc[7], pre[8];
            for (int k = 0; k < nr; ++k) {
                int n = s_edge_n[m][k];
                toc[k] = fast_tanh(-(tot[n] - tov[n][s_edge_j[m][k]]) / 2);
            }
            pre[0] = 1.0f;
            for (int k = 0; k < nr; ++k) pre[k + 1] = pre[k] * toc[k];
            float suf = 1.0f;
            for (int k = nr - 1; k >= 0; --k) {
                tov[s_edge_n[m][k]][s_edge_j[m][k]] = -2 * fast_atanh(pre[k] * suf);
                suf *= toc[k];
            }
        }
    }
    return min_err;
}

/* ---- candidate search: ft8_lib decode.c (MIT) with a frequency mask ---------- */
static int sync_score(const ftx_waterfall_t *wf, const ftx_candidate_t *c)
{
    const bool ft4 = wf->protocol == FTX_PROTOCOL_FT4;
    const int nsync = ft4 ? FT4_NUM_SYNC : FT8_NUM_SYNC, lsync = ft4 ? FT4_LENGTH_SYNC : FT8_LENGTH_SYNC;
    const int soff = ft4 ? FT4_SYNC_OFFSET : FT8_SYNC_OFFSET, maxtone = ft4 ? 3 : 7;
    int off = ((c->time_offset * wf->time_osr + c->time_sub) * wf->freq_osr + c->freq_sub) * wf->num_bins + c->freq_offset;
    const uint8_t *mag = wf->mag + off;
    int score = 0, num = 0;
    for (int m = 0; m < nsync; ++m)
        for (int k = 0; k < lsync; ++k) {
            int block = (ft4 ? 1 : 0) + soff * m + k;
            int abs_b = c->time_offset + block;
            if (abs_b < 0) continue;
            if (abs_b >= wf->num_blocks) break;
            const uint8_t *p = mag + block * wf->block_stride;
            int sm = ft4 ? kFT4_Costas_pattern[m][k] : kFT8_Costas_pattern[k];
            if (sm > 0) { score += p[sm] - p[sm - 1]; ++num; }
            if (sm < maxtone) { score += p[sm] - p[sm + 1]; ++num; }
            if (k > 0 && abs_b > 0) { score += p[sm] - p[sm - wf->block_stride]; ++num; }
            if (k + 1 < lsync && abs_b + 1 < wf->num_blocks) { score += p[sm] - p[sm + wf->block_stride]; ++num; }
        }
    return num > 0 ? score / num : 0;
}

/* sync_score for FT8 when all 21 Costas blocks and their neighbours exist:
 * no bounds checks, 4 differences per block except the group ends */
static int sync_score_ft8_inner(const uint8_t *mag, int stride)
{
    int score = 0;
    for (int m = 0; m < FT8_NUM_SYNC; ++m)
        for (int k = 0; k < FT8_LENGTH_SYNC; ++k) {
            const uint8_t *p = mag + (FT8_SYNC_OFFSET * m + k) * stride + kFT8_Costas_pattern[k];
            int sm = kFT8_Costas_pattern[k];
            if (sm > 0) score += p[0] - p[-1];
            if (sm < 7) score += p[0] - p[1];
            if (k > 0) score += p[0] - p[-stride];
            if (k + 1 < FT8_LENGTH_SYNC) score += p[0] - p[stride];
        }
    return score;
}
static int s_ft8_num;           /* differences in the inner case */

static void heap_down(ftx_candidate_t *h, int n)
{
    int cur = 0;
    for (;;) {
        int l = 2 * cur + 1, r = l + 1, sm = cur;
        if (l < n && h[l].score < h[sm].score) sm = l;
        if (r < n && h[r].score < h[sm].score) sm = r;
        if (sm == cur) break;
        ftx_candidate_t t = h[sm]; h[sm] = h[cur]; h[cur] = t;
        cur = sm;
    }
}
static void heap_up(ftx_candidate_t *h, int n)
{
    int cur = n - 1;
    while (cur > 0) {
        int par = (cur - 1) / 2;
        if (!(h[cur].score < h[par].score)) break;
        ftx_candidate_t t = h[par]; h[par] = h[cur]; h[cur] = t;
        cur = par;
    }
}

int ftxd_find_candidates(const ftx_waterfall_t *wf, int num, ftx_candidate_t heap[], int min_score, const uint8_t *vmask)
{
    const int ntones = wf->protocol == FTX_PROTOCOL_FT4 ? 4 : 8;
    const int nn = wf->protocol == FTX_PROTOCOL_FT4 ? FT4_NN : FT8_NN;
    /* ft8_lib searches start blocks -10..19; FT4 also needs later starts (DT
     * up to ~+1 s is 27 FT4 symbols): allow anything that still ends within
     * 8 symbols of the capture */
    int t_end = wf->num_blocks - nn + 8;
    if (t_end < 20) t_end = 20;
    int n = 0;
    ftx_candidate_t c;
    const bool ft8 = wf->protocol != FTX_PROTOCOL_FT4;
    if (ft8 && !s_ft8_num) {
        for (int k = 0; k < FT8_LENGTH_SYNC; ++k)
            s_ft8_num += (kFT8_Costas_pattern[k] > 0) + (kFT8_Costas_pattern[k] < 7) + (k > 0) + (k + 1 < FT8_LENGTH_SYNC);
        s_ft8_num *= FT8_NUM_SYNC;
    }
    /* inner case: blocks time_offset .. time_offset + 2*36 + 6 all inside */
    const int t_in_hi = wf->num_blocks - (FT8_SYNC_OFFSET * (FT8_NUM_SYNC - 1) + FT8_LENGTH_SYNC);
    for (c.time_sub = 0; c.time_sub < wf->time_osr; ++c.time_sub)
        for (c.freq_sub = 0; c.freq_sub < wf->freq_osr; ++c.freq_sub)
            for (c.time_offset = -10; c.time_offset < t_end; ++c.time_offset)
                for (c.freq_offset = 0; c.freq_offset + ntones - 1 < wf->num_bins; ++c.freq_offset) {
                    if (vmask && !vmask[c.freq_offset * wf->freq_osr + c.freq_sub]) continue;
                    if (ft8 && c.time_offset >= 0 && c.time_offset <= t_in_hi) {
                        int off = ((c.time_offset * wf->time_osr + c.time_sub) * wf->freq_osr + c.freq_sub) * wf->num_bins + c.freq_offset;
                        c.score = (int16_t)(sync_score_ft8_inner(wf->mag + off, wf->block_stride) / s_ft8_num);
                    } else
                        c.score = (int16_t)sync_score(wf, &c);
                    if (c.score < min_score) continue;
                    if (n == num && c.score > heap[0].score) { heap[0] = heap[--n]; heap_down(heap, n); }
                    if (n < num) { heap[n++] = c; heap_up(heap, n); }
                }
    for (int len = n; len > 1; --len) {          /* heap sort: descending score */
        ftx_candidate_t t = heap[len - 1]; heap[len - 1] = heap[0]; heap[0] = t;
        heap_down(heap, len - 1);
    }
    return n;
}

static void pack_bits(const uint8_t *bits, int n, uint8_t *out)
{
    memset(out, 0, (n + 7) / 8);
    for (int i = 0; i < n; ++i) if (bits[i]) out[i / 8] |= (uint8_t)(0x80u >> (i % 8));
}

bool ftxd_decode(const float llr_in[FTX_LDPC_N], const ftxd_ap_t *ap, ftx_protocol_t proto, int max_iters,
                 ftx_message_t *msg, ftxd_status_t *st)
{
    float llr[FTX_LDPC_N];
    uint8_t cw[FTX_LDPC_N];
    memcpy(llr, llr_in, sizeof llr);
    st->crc_ok = false;
    st->hard_errors = FTX_LDPC_N;
    if (ap && ap->nbits) {
        float mx = 0;
        for (int i = 0; i < FTX_LDPC_N; ++i) mx = max2(mx, fabsf(llr[i]));
        float apmag = 1.1f * mx;
        for (int i = 0; i < ap->nbits; ++i) llr[ap->idx[i]] = ap->val[i] ? apmag : -apmag;
    }
    st->ldpc_errors = bp(llr, max_iters, cw);
    if (st->ldpc_errors > 0) return false;
    int ones = 0;
    for (int i = 0; i < FTX_LDPC_N; ++i) ones += cw[i];
    if (!ones) return false;                     /* all-zero codeword: CRC 0, not a message */
    if (ap) for (int i = 0; i < ap->nbits; ++i) if (cw[ap->idx[i]] != ap->val[i]) return false;

    int he = 0;
    for (int i = 0; i < FTX_LDPC_N; ++i) he += ((llr_in[i] > 0) != (cw[i] != 0));
    st->hard_errors = he;

    uint8_t a91[FTX_LDPC_K_BYTES];
    pack_bits(cw, FTX_LDPC_K, a91);
    uint16_t crc_rx = ftx_extract_crc(a91);
    a91[9] &= 0xF8;
    a91[10] = 0;
    uint16_t crc = ftx_compute_crc(a91, 96 - 14);
    if (crc != crc_rx) return false;
    st->crc_ok = true;
    msg->hash = crc;
    for (int i = 0; i < 10; ++i)
        msg->payload[i] = (proto == FTX_PROTOCOL_FT4) ? (uint8_t)(a91[i] ^ kFT4_XOR_sequence[i]) : a91[i];
    return true;
}

/* ---- AP bit sets ---------------------------------------------------------- */
static bool no_lookup(ftx_callsign_hash_type_t t, uint32_t h, char *c) { (void)t; (void)h; c[0] = 0; return false; }
static void no_save(const char *c, uint32_t h) { (void)c; (void)h; }
static ftx_callsign_hash_interface_t s_nohash = { no_lookup, no_save };

static int payload_bit(const uint8_t *p, int i) { return (p[i / 8] >> (7 - i % 8)) & 1; }

bool ftxd_ap_build(ftxd_ap_t *ap, int type, ftx_protocol_t proto, const char *mycall, const char *dxcall)
{
    memset(ap, 0, sizeof *ap);
    int last;                                     /* known: bits 0..last, plus i3 (74..76) */
    const size_t maxlen = 11;
    switch (type) {
    case FTXD_AP_CQ: last = 28; break;
    case FTXD_AP_MYCALL:
        if (!mycall || !mycall[0] || strlen(mycall) > maxlen) return false;
        last = 28; break;
    case FTXD_AP_MYCALL_DXCALL:
        if (!mycall || !mycall[0] || !dxcall || !dxcall[0] || strlen(mycall) > maxlen || strlen(dxcall) > maxlen) return false;
        last = 57; break;
    default: return false;
    }
    ftx_message_t m;
    if (ftx_message_encode_std(&m, &s_nohash, type == FTXD_AP_CQ ? "CQ" : mycall,
                               type == FTXD_AP_MYCALL_DXCALL ? dxcall : "K1ABC", "FN42") != FTX_MESSAGE_RC_OK)
        return false;
    /* standard message (i3 = 1) only */
    if (payload_bit(m.payload, 74) || payload_bit(m.payload, 75) || !payload_bit(m.payload, 76)) return false;
    uint8_t x[10];
    for (int i = 0; i < 10; ++i) x[i] = (proto == FTX_PROTOCOL_FT4) ? (uint8_t)(m.payload[i] ^ kFT4_XOR_sequence[i]) : m.payload[i];
    int n = 0;
    for (int i = 0; i <= last; ++i) { ap->idx[n] = (uint8_t)i; ap->val[n] = (uint8_t)payload_bit(x, i); ++n; }
    for (int i = 74; i <= 76; ++i) { ap->idx[n] = (uint8_t)i; ap->val[n] = (uint8_t)payload_bit(x, i); ++n; }
    ap->nbits = n;
    ap->type = type;
    return true;
}

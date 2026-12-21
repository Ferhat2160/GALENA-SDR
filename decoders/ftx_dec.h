/* ftx_dec.h — candidate decoding on top of ft8_lib's waterfall: bit
 * likelihoods, LDPC (ft8_lib bp_decode), CRC, and a-priori (AP) decoding.
 *
 * AP decoding fixes the LLRs of message bits that are known in advance (e.g. the
 * first field is "CQ", or our own callsign) and runs LDPC again on a candidate
 * that failed. It reaches ~1-2 dB deeper on such messages; to keep false decodes
 * out, an AP decode is accepted only when the decoded codeword agrees with the
 * received hard decisions closely enough (ftxd_status_t.hard_errors).
 *
 * Portable (host-testable): no CMSIS, no allocation.
 */
#ifndef FTX_DEC_H
#define FTX_DEC_H

#include <stdbool.h>
#include <stdint.h>

#include <ft8/decode.h>
#include <ft8/message.h>
#include <ft8/constants.h>

/* LLR metric: how symbol bins turn into bit likelihoods */
typedef enum {
    FTXD_METRIC_DB = 0,     /* ft8_lib: max(dB | bit=1) - max(dB | bit=0) */
    FTXD_METRIC_AMP = 1,    /* WSJT-X style: same on linear amplitudes */
} ftxd_metric_t;

/* AP types (numbering as WSJT-X FT8 "a1".."a3") */
enum { FTXD_AP_NONE = 0, FTXD_AP_CQ = 1, FTXD_AP_MYCALL = 2, FTXD_AP_MYCALL_DXCALL = 3, FTXD_AP_MAX = 4 };

typedef struct {
    int     type;           /* FTXD_AP_* */
    int     nbits;          /* number of known message bits */
    uint8_t idx[77];        /* known bit positions (0..76) */
    uint8_t val[77];        /* their values in the transmitted codeword (FT4 XOR applied) */
} ftxd_ap_t;

typedef struct {
    int ldpc_errors;        /* unsatisfied parity checks (0 = codeword) */
    int hard_errors;        /* codeword bits that disagree with the received hard decisions */
    bool crc_ok;
} ftxd_status_t;

/* ft8_lib's ftx_find_candidates (Costas sync score, top-N heap, sorted by
 * score), optionally restricted to candidates whose waterfall sub-bin
 * v = freq_offset*freq_osr + freq_sub has vmask[v] != 0 (vmask NULL = all). */
int ftxd_find_candidates(const ftx_waterfall_t *wf, int num, ftx_candidate_t heap[], int min_score, const uint8_t *vmask);

/* Extract 174 normalised LLRs (log p1/p0) for a candidate. */
void ftxd_llr(const ftx_waterfall_t *wf, const ftx_candidate_t *cand, ftxd_metric_t metric, float llr[FTX_LDPC_N]);

/* Scale an LLR set to the variance ft8_lib's BP was tuned for. */
void ftxd_normalize(float llr[FTX_LDPC_N]);

/* LDPC + CRC. ap may be NULL. llr is not modified. On success fills msg
 * (payload + hash as ft8_lib) and returns true. */
bool ftxd_decode(const float llr[FTX_LDPC_N], const ftxd_ap_t *ap, ftx_protocol_t proto, int max_iters,
                 ftx_message_t *msg, ftxd_status_t *st);

/* Build the AP bit set for a type from callsigns (mycall/dxcall may be NULL for
 * FTXD_AP_CQ). Returns false if the type cannot be built (e.g. a nonstandard
 * call that does not pack into a standard message). */
bool ftxd_ap_build(ftxd_ap_t *ap, int type, ftx_protocol_t proto, const char *mycall, const char *dxcall);

#endif

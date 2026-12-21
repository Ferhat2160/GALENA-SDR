/* wspr_msg.h — WSPR message packing/unpacking, convolutional encoder,
 * interleaver, sync vector and the compound-callsign hash table.
 *
 * Ported from wsprd (WSJT-X lib/wsprd: wsprd_utils.c, wsprsim_utils.c,
 * fano.c encode(), nhash.c), Copyright K1JT, K9AN, KA9Q; GPLv3.
 * Changes: no malloc, bounded string handling, a small hash table (WSPR_HASH_SLOTS
 * entries) instead of wsprd's 32768 x 18 byte tables, type-2 two-digit suffix
 * packed as the Fortran WSPR encoder does (wsprsim_utils.c overflows it).
 *
 * Portable C, host-testable.
 */
#ifndef WSPR_MSG_H
#define WSPR_MSG_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define WSPR_NSYM      162
#define WSPR_NBITS     81         /* 50 message bits + 31 zero tail bits   */
#define WSPR_MSG_LEN   24         /* longest text "<PJ4/K1ABC> FK52UD 37" + NUL */
#define WSPR_HASH_SLOTS 64

extern const uint8_t wspr_sync_vec[WSPR_NSYM];     /* "pr3" sync vector */

/* 15-bit callsign hash (Bob Jenkins lookup3 hashlittle, initval 146) as wsprd. */
uint32_t wspr_nhash(const char *s, size_t len);

/* Pack a text message into 11 data bytes (50 bits, rest zero).
 * Accepts "K1ABC FN42 37" (type 1), "PJ4/K1ABC 37" / "K1ABC/P 37" (type 2),
 * "<K1ABC> FN42AX 37" (type 3). Returns the type (1..3) or 0 if not encodable. */
int  wspr_pack(const char *msg, uint8_t data[11]);

/* Channel symbols (0..3) from 11 data bytes: K=32 r=1/2 code, interleave, sync. */
void wspr_data_to_symbols(const uint8_t data[11], uint8_t sym[WSPR_NSYM]);

/* wspr_pack + wspr_data_to_symbols. Returns type or 0. */
int  wspr_encode(const char *msg, uint8_t sym[WSPR_NSYM]);

void wspr_interleave(uint8_t s[WSPR_NSYM]);
void wspr_deinterleave(uint8_t s[WSPR_NSYM]);

/* Unpack decoded data bytes (first 7 used). Updates the hash table for type 1/2.
 * Writes the message text and the bare callsign (for de-duplication).
 * Returns the type (1..3), or 0 if the message is not plausible (wsprd "noprint"). */
int  wspr_unpack(const uint8_t data[11], char text[WSPR_MSG_LEN], char call[16]);

/* Hash table of callsigns seen in type 1/2 messages (to resolve type 3). */
void wspr_hash_clear(void);
void wspr_hash_add(const char *call);
bool wspr_hash_lookup(uint32_t h15, char call[16]);

#endif

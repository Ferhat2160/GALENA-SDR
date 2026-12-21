/* mesh_rx.h — Meshtastic receive-only decoder on top of decoders/lora_rx.c.
 *
 * Per LoRa packet that passes its CRC:
 *   - the 16-byte plaintext header (meshtastic/firmware src/mesh/RadioInterface.h
 *     PacketHeader): to, from, id (u32 LE), flags (hop_limit bits 0-2, want_ack
 *     0x08, via_mqtt 0x10, hop_start bits 5-7), channel hash, next_hop, relay_node;
 *   - if the channel hash equals the configured channel's (xor of the name bytes
 *     ^ xor of the key bytes; "LongFast" + default key = 0x08), AES-CTR
 *     decryption (CryptoEngine.cpp: 16-byte key -> AES-128, nonce = packet id
 *     as u64 LE, from node u32 LE, 4 zero bytes; 4-byte big-endian block
 *     counter in the last bytes), then meshtastic.Data protobuf: portnum +
 *     payload; TEXT_MESSAGE_APP, POSITION_APP (latitude_i, longitude_i,
 *     altitude), NODEINFO_APP (User id, long_name, short_name, hw_model),
 *     TELEMETRY_APP (device metrics battery/voltage/channel util/air util/uptime,
 *     environment temperature/humidity/pressure) are decoded, other ports are
 *     reported by name/number;
 *   - other channel hashes (private channels, PKI direct messages with hash 0)
 *     are reported with the header only ("encrypted").
 *
 * Default configuration: Meshtastic LongFast (SF11, BW 250 kHz, CR 4/5, sync
 * 0x2B, preamble 16), default channel "LongFast" with the public default key
 * (PSK index 1). AU/NZ region ANZ (915-928 MHz) default slot: 919.875 MHz
 * (mesh_channel_freq_hz()).
 *
 * Memory: mesh_rx_create() allocates the LoRa PHY (lora_rx_mem_bytes()) plus
 * this ~1 KB wrapper. The 160 kHz IQ ring lives in dsp/wide_iq (the caller's).
 */
#ifndef MESH_RX_H
#define MESH_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lora_rx.h"

typedef struct {
    lora_rx_cfg_t phy;
    char    channel_name[16];    /* "LongFast" (the preset name is the default channel name) */
    uint8_t psk[32];             /* channel key; 16 bytes -> AES-128, 32 -> AES-256 (not supported: header only) */
    int     psk_len;
} mesh_rx_cfg_t;

typedef enum {
    MESH_PRESET_LONG_FAST = 0,   /* SF11 BW250 CR4/5 (Meshtastic default) */
    MESH_PRESET_LONG_SLOW,       /* SF12 BW125 CR4/8 */
    MESH_PRESET_LONG_MODERATE,   /* SF11 BW125 CR4/8 */
    MESH_PRESET_MEDIUM_SLOW,     /* SF10 BW250 CR4/5 */
    MESH_PRESET_MEDIUM_FAST,     /* SF9  BW250 CR4/5 */
    MESH_PRESET_SHORT_SLOW,      /* SF8  BW250 CR4/5 */
    MESH_PRESET_SHORT_FAST,      /* SF7  BW250 CR4/5 */
} mesh_preset_t;

#define MESH_TEXT_MAX 240

typedef struct {
    /* PHY */
    int      sf, bw_hz, cr;
    float    level_dbfs, snr_db, cfo_hz, drift_ppm;
    /* header */
    uint32_t to, from, id;
    uint8_t  flags, channel, next_hop, relay_node;
    int      hop_limit, hop_start;
    bool     want_ack, via_mqtt;
    /* payload */
    bool     decrypted;          /* channel matched and the Data protobuf parsed */
    bool     undecodable;        /* channel hash is ours but the Data protobuf did not parse: another
                                  * channel with the same 8-bit hash, or a corrupt packet that passed
                                  * the 16-bit CRC by chance (~1 in 65536 corrupt decodes, so seen
                                  * near the sensitivity limit). A UI may hide these. */
    int      portnum;            /* -1 when not decrypted */
    const char *portname;
    bool     want_response;
    uint32_t request_id, reply_id;
    char     text[MESH_TEXT_MAX + 1];           /* TEXT_MESSAGE_APP */
    bool     has_pos;
    double   lat, lon;                          /* degrees */
    int32_t  alt_m;
    bool     has_alt;
    bool     has_user;
    char     user_id[16], long_name[40], short_name[8];
    int      hw_model;
    bool     has_dev;                           /* TELEMETRY device metrics */
    int      battery;                           /* %, -1 unknown (101 = powered) */
    float    voltage, ch_util, air_util;
    uint32_t uptime_s;
    bool     has_env;
    float    temperature, humidity, pressure;   /* NaN when absent */
    const uint8_t *payload;      /* Data.payload (decrypted) or the encrypted bytes */
    int      payload_len;
    char     summary[160];
    uint8_t  buf[LORA_MAX_PAYLOAD];             /* storage for the decrypted bytes */
} mesh_pkt_t;

typedef void (*mesh_rx_cb)(const mesh_pkt_t *pkt, void *user);
typedef struct mesh_rx mesh_rx_t;

void   mesh_rx_default_cfg(mesh_rx_cfg_t *c);                /* LongFast, default channel */
void   mesh_rx_set_preset(mesh_rx_cfg_t *c, mesh_preset_t p); /* PHY + channel name for a preset */
mesh_rx_t *mesh_rx_create(const mesh_rx_cfg_t *c, mesh_rx_cb cb, void *user);
void   mesh_rx_destroy(mesh_rx_t *rx);
size_t mesh_rx_mem_bytes(const mesh_rx_t *rx);
/* n complex samples (re,im int16 interleaved) at 160 kHz, chunks of any size (1024 typical) */
void   mesh_rx_process(mesh_rx_t *rx, const int16_t *iq, size_t n);
lora_rx_t *mesh_rx_phy(mesh_rx_t *rx);                  /* stats, reset */

/* Parse one LoRa payload (used by mesh_rx_process; public for tests). */
bool   mesh_parse(const mesh_rx_cfg_t *c, const uint8_t *data, int len, mesh_pkt_t *out);

/* Helpers */
uint8_t mesh_channel_hash(const char *name, const uint8_t *key, int keylen);
/* Meshtastic default slot: djb2(name) % floor((f_hi - f_lo) / (spacing + bw)),
 * f = f_lo + bw/2 + slot * bw. ANZ: 915e6, 928e6, 0, 250e3, "LongFast" -> 919.875 MHz. */
double  mesh_channel_freq_hz(double f_lo_hz, double f_hi_hz, double spacing_hz, double bw_hz, const char *name);
const char *mesh_portnum_name(int portnum);
/* AES-128 forward cipher (FIPS-197) and Meshtastic CTR */
void   mesh_aes128_encrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);
void   mesh_aes_ctr(const uint8_t key[16], uint32_t from, uint32_t id, uint8_t *buf, int len);
extern const uint8_t mesh_default_psk[16];

#endif

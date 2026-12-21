/* mesh_rx.c — Meshtastic layer (header, AES-CTR, protobuf), see mesh_rx.h.
 * GPLv3 (Malahit-DSP open firmware). */
#include "mesh_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Meshtastic default channel key (PSK index 1), public (meshtastic/firmware Channels.h) */
const uint8_t mesh_default_psk[16] = {
    0xd4, 0xf1, 0xbb, 0x3a, 0x20, 0x29, 0x07, 0x59, 0xf0, 0xbc, 0xff, 0xab, 0xcf, 0x4e, 0x69, 0x01,
};

struct mesh_rx {
    mesh_rx_cfg_t c;
    mesh_rx_cb cb;
    void *user;
    lora_rx_t *phy;
    mesh_pkt_t pkt;
};

/* ------------------------------------------------------------------ AES-128 */

static const uint8_t sbox[256] = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16,
};

static inline uint8_t xt(uint8_t x) { return (uint8_t)((x << 1) ^ ((x & 0x80) ? 0x1b : 0)); }

void mesh_aes128_encrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    uint8_t rk[16], s[16];
    memcpy(rk, key, 16);
    for (int i = 0; i < 16; ++i) s[i] = in[i] ^ rk[i];
    uint8_t rcon = 1;
    for (int round = 1; round <= 10; ++round) {
        /* next round key */
        uint8_t t0 = sbox[rk[13]] ^ rcon, t1 = sbox[rk[14]], t2 = sbox[rk[15]], t3 = sbox[rk[12]];
        rcon = xt(rcon);
        rk[0] ^= t0; rk[1] ^= t1; rk[2] ^= t2; rk[3] ^= t3;
        for (int i = 4; i < 16; ++i) rk[i] ^= rk[i - 4];
        /* SubBytes + ShiftRows (state is column-major: s[4c + r]) */
        uint8_t t[16];
        for (int c = 0; c < 4; ++c)
            for (int r = 0; r < 4; ++r) t[4 * c + r] = sbox[s[4 * ((c + r) & 3) + r]];
        /* MixColumns (not in the last round) */
        if (round < 10) {
            for (int c = 0; c < 4; ++c) {
                uint8_t a0 = t[4 * c], a1 = t[4 * c + 1], a2 = t[4 * c + 2], a3 = t[4 * c + 3];
                uint8_t all = a0 ^ a1 ^ a2 ^ a3;
                t[4 * c]     = a0 ^ all ^ xt(a0 ^ a1);
                t[4 * c + 1] = a1 ^ all ^ xt(a1 ^ a2);
                t[4 * c + 2] = a2 ^ all ^ xt(a2 ^ a3);
                t[4 * c + 3] = a3 ^ all ^ xt(a3 ^ a0);
            }
        }
        for (int i = 0; i < 16; ++i) s[i] = t[i] ^ rk[i];
    }
    memcpy(out, s, 16);
}

void mesh_aes_ctr(const uint8_t key[16], uint32_t from, uint32_t id, uint8_t *buf, int len)
{
    uint8_t ctr[16] = {0}, ks[16];
    /* CryptoEngine::initNonce: packet id as uint64 LE, then the from node u32 LE */
    for (int i = 0; i < 4; ++i) { ctr[i] = (uint8_t)(id >> (8 * i)); ctr[8 + i] = (uint8_t)(from >> (8 * i)); }
    for (int off = 0; off < len; off += 16) {
        mesh_aes128_encrypt(key, ctr, ks);
        int n = len - off < 16 ? len - off : 16;
        for (int i = 0; i < n; ++i) buf[off + i] ^= ks[i];
        /* rweather CTR, counter size 4: big-endian increment of the last 4 bytes */
        for (int i = 15; i >= 12; --i) if (++ctr[i]) break;
    }
}

/* ------------------------------------------------------------------ helpers */

uint8_t mesh_channel_hash(const char *name, const uint8_t *key, int keylen)
{
    uint8_t h = 0;
    for (const char *p = name; *p; ++p) h ^= (uint8_t)*p;
    for (int i = 0; i < keylen; ++i) h ^= key[i];
    return h;
}

double mesh_channel_freq_hz(double f_lo, double f_hi, double spacing, double bw, const char *name)
{
    uint32_t hash = 5381;
    for (const unsigned char *p = (const unsigned char *)name; *p; ++p) hash = ((hash << 5) + hash) + *p;
    uint32_t nch = (uint32_t)floor((f_hi - f_lo) / (spacing + bw));
    if (nch == 0) return 0.0;
    uint32_t slot = hash % nch;
    return f_lo + bw / 2.0 + slot * bw;
}

const char *mesh_portnum_name(int p)
{
    switch (p) {
    case 0: return "UNKNOWN";
    case 1: return "TEXT";
    case 2: return "REMOTE_HW";
    case 3: return "POSITION";
    case 4: return "NODEINFO";
    case 5: return "ROUTING";
    case 6: return "ADMIN";
    case 7: return "TEXT_COMPR";
    case 8: return "WAYPOINT";
    case 9: return "AUDIO";
    case 10: return "DETECTION";
    case 11: return "ALERT";
    case 12: return "KEY_VERIFY";
    case 13: return "REMOTE_SHELL";
    case 32: return "REPLY";
    case 33: return "IP_TUNNEL";
    case 34: return "PAXCOUNTER";
    case 35: return "STORE_FWD_PP";
    case 36: return "NODE_STATUS";
    case 37: return "MESH_BEACON";
    case 38: return "PAGING";
    case 64: return "SERIAL";
    case 65: return "STORE_FWD";
    case 66: return "RANGE_TEST";
    case 67: return "TELEMETRY";
    case 68: return "ZPS";
    case 69: return "SIMULATOR";
    case 70: return "TRACEROUTE";
    case 71: return "NEIGHBORINFO";
    case 72: return "ATAK_PLUGIN";
    case 73: return "MAP_REPORT";
    case 74: return "POWERSTRESS";
    case 75: return "LORAWAN_BRIDGE";
    case 76: return "RETICULUM";
    case 77: return "CAYENNE";
    case 78: return "ATAK_V2";
    case 79: return "LORA_OTA";
    case 112: return "GROUPALARM";
    case 256: return "PRIVATE";
    case 257: return "ATAK_FWD";
    default: return "PORT";
    }
}

/* ------------------------------------------------------------------ protobuf */

typedef struct {
    const uint8_t *p, *end;
} pb_t;

typedef struct {
    int field, wt;
    uint64_t v;               /* varint / fixed value */
    const uint8_t *d;         /* length-delimited data */
    int len;
} pb_field_t;

static bool pb_varint(pb_t *b, uint64_t *v)
{
    uint64_t r = 0;
    for (int s = 0; s < 64; s += 7) {
        if (b->p >= b->end) return false;
        uint8_t c = *b->p++;
        r |= (uint64_t)(c & 0x7f) << s;
        if (!(c & 0x80)) { *v = r; return true; }
    }
    return false;
}

/* 1 = field read, 0 = end, -1 = malformed */
static int pb_next(pb_t *b, pb_field_t *f)
{
    if (b->p >= b->end) return 0;
    uint64_t key;
    if (!pb_varint(b, &key)) return -1;
    f->field = (int)(key >> 3);
    f->wt = (int)(key & 7);
    if (f->field == 0) return -1;
    switch (f->wt) {
    case 0: return pb_varint(b, &f->v) ? 1 : -1;
    case 1:
        if (b->end - b->p < 8) return -1;
        f->v = 0;
        for (int i = 0; i < 8; ++i) f->v |= (uint64_t)b->p[i] << (8 * i);
        b->p += 8;
        return 1;
    case 5:
        if (b->end - b->p < 4) return -1;
        f->v = (uint32_t)(b->p[0] | b->p[1] << 8 | b->p[2] << 16 | (uint32_t)b->p[3] << 24);
        b->p += 4;
        return 1;
    case 2: {
        uint64_t l;
        if (!pb_varint(b, &l) || l > (uint64_t)(b->end - b->p)) return -1;
        f->d = b->p;
        f->len = (int)l;
        b->p += l;
        return 1;
    }
    default: return -1;
    }
}

static float pb_float(uint64_t v)
{
    uint32_t u = (uint32_t)v;
    float f;
    memcpy(&f, &u, 4);
    return f;
}

static void copy_str(char *dst, size_t cap, const uint8_t *s, int len)
{
    size_t n = (size_t)len < cap - 1 ? (size_t)len : cap - 1;
    for (size_t i = 0; i < n; ++i) dst[i] = (s[i] < 0x20 || s[i] == 0x7f) ? ' ' : (char)s[i];
    dst[n] = 0;
}

static void parse_position(mesh_pkt_t *o, const uint8_t *d, int len)
{
    pb_t b = { d, d + len };
    pb_field_t f;
    bool la = false, lo = false;
    int32_t lat = 0, lon = 0;
    while (pb_next(&b, &f) == 1) {
        if (f.field == 1 && f.wt == 5) { lat = (int32_t)(uint32_t)f.v; la = true; }
        else if (f.field == 2 && f.wt == 5) { lon = (int32_t)(uint32_t)f.v; lo = true; }
        else if (f.field == 3 && f.wt == 0) { o->alt_m = (int32_t)(uint32_t)f.v; o->has_alt = true; }
    }
    if (la && lo) { o->has_pos = true; o->lat = lat * 1e-7; o->lon = lon * 1e-7; }
}

static void parse_user(mesh_pkt_t *o, const uint8_t *d, int len)
{
    pb_t b = { d, d + len };
    pb_field_t f;
    while (pb_next(&b, &f) == 1) {
        if (f.wt == 2 && f.field == 1) copy_str(o->user_id, sizeof o->user_id, f.d, f.len);
        else if (f.wt == 2 && f.field == 2) copy_str(o->long_name, sizeof o->long_name, f.d, f.len);
        else if (f.wt == 2 && f.field == 3) copy_str(o->short_name, sizeof o->short_name, f.d, f.len);
        else if (f.wt == 0 && f.field == 5) o->hw_model = (int)f.v;
    }
    o->has_user = true;
}

static void parse_telemetry(mesh_pkt_t *o, const uint8_t *d, int len)
{
    pb_t b = { d, d + len };
    pb_field_t f;
    while (pb_next(&b, &f) == 1) {
        if (f.wt != 2) continue;
        pb_t s = { f.d, f.d + f.len };
        pb_field_t g;
        if (f.field == 2) {
            o->has_dev = true;
            while (pb_next(&s, &g) == 1) {
                if (g.field == 1 && g.wt == 0) o->battery = (int)g.v;
                else if (g.field == 2 && g.wt == 5) o->voltage = pb_float(g.v);
                else if (g.field == 3 && g.wt == 5) o->ch_util = pb_float(g.v);
                else if (g.field == 4 && g.wt == 5) o->air_util = pb_float(g.v);
                else if (g.field == 5 && g.wt == 0) o->uptime_s = (uint32_t)g.v;
            }
        } else if (f.field == 3) {
            o->has_env = true;
            while (pb_next(&s, &g) == 1) {
                if (g.field == 1 && g.wt == 5) o->temperature = pb_float(g.v);
                else if (g.field == 2 && g.wt == 5) o->humidity = pb_float(g.v);
                else if (g.field == 3 && g.wt == 5) o->pressure = pb_float(g.v);
            }
        }
    }
}

/* meshtastic.Data; false if it does not parse (wrong key, corrupt) */
static bool parse_data(mesh_pkt_t *o, const uint8_t *d, int len)
{
    pb_t b = { d, d + len };
    pb_field_t f;
    int r, port = -1;
    const uint8_t *pl = NULL;
    int pll = 0;
    while ((r = pb_next(&b, &f)) == 1) {
        if (f.field == 1 && f.wt == 0) port = (int)f.v;
        else if (f.field == 2 && f.wt == 2) { pl = f.d; pll = f.len; }
        else if (f.field == 3 && f.wt == 0) o->want_response = f.v != 0;
        else if (f.field == 6 && f.wt == 5) o->request_id = (uint32_t)f.v;
        else if (f.field == 7 && f.wt == 5) o->reply_id = (uint32_t)f.v;
        else if (f.field > 15) return false;       /* Data has fields 1..10 */
    }
    if (r < 0 || port < 0 || port > 511) return false;
    o->portnum = port;
    o->portname = mesh_portnum_name(port);
    o->payload = pl;
    o->payload_len = pll;
    if (!pl) return true;
    switch (port) {
    case 1: copy_str(o->text, sizeof o->text, pl, pll); break;
    case 3: parse_position(o, pl, pll); break;
    case 4: parse_user(o, pl, pll); break;
    case 67: parse_telemetry(o, pl, pll); break;
    default: break;
    }
    return true;
}

static void node_str(char *s, size_t n, uint32_t id)
{
    if (id == 0xFFFFFFFFu) snprintf(s, n, "^all");
    else snprintf(s, n, "!%08lx", (unsigned long)id);
}

static void summarise(mesh_pkt_t *o)
{
    char from[12], to[12];
    node_str(from, sizeof from, o->from);
    node_str(to, sizeof to, o->to);
    int n = snprintf(o->summary, sizeof o->summary, "%s>%s ", from, to);
    char *s = o->summary + n;
    size_t cap = sizeof o->summary - (size_t)n;
    if (!o->decrypted) {
        snprintf(s, cap, "%s ch %02X %dB hop %d/%d", o->undecodable ? "undecodable" : "encrypted", o->channel,
                 o->payload_len, o->hop_limit, o->hop_start);
        return;
    }
    switch (o->portnum) {
    case 1: snprintf(s, cap, "TEXT: %.140s", o->text); break;
    case 3:
        if (o->has_pos) snprintf(s, cap, "POS %.5f %.5f %ldm", o->lat, o->lon, (long)o->alt_m);
        else snprintf(s, cap, "POS (none)");
        break;
    case 4: snprintf(s, cap, "NODE %s \"%s\" (%s) hw %d", o->user_id, o->long_name, o->short_name, o->hw_model); break;
    case 67:
        if (o->has_dev) snprintf(s, cap, "TELEM bat %d%% %.2fV ch %.1f%% air %.1f%%", o->battery, o->voltage, o->ch_util, o->air_util);
        else if (o->has_env) snprintf(s, cap, "TELEM %.1fC %.0f%% %.1fhPa", o->temperature, o->humidity, o->pressure);
        else snprintf(s, cap, "TELEM");
        break;
    default: snprintf(s, cap, "%s(%d) %dB", o->portname, o->portnum, o->payload_len); break;
    }
}

bool mesh_parse(const mesh_rx_cfg_t *c, const uint8_t *data, int len, mesh_pkt_t *o)
{
    memset(o, 0, sizeof *o);
    o->portnum = -1;
    o->portname = "";
    o->battery = -1;
    o->temperature = o->humidity = o->pressure = NAN;
    if (len < 16 || len > LORA_MAX_PAYLOAD) return false;
    o->to = (uint32_t)(data[0] | data[1] << 8 | data[2] << 16 | (uint32_t)data[3] << 24);
    o->from = (uint32_t)(data[4] | data[5] << 8 | data[6] << 16 | (uint32_t)data[7] << 24);
    o->id = (uint32_t)(data[8] | data[9] << 8 | data[10] << 16 | (uint32_t)data[11] << 24);
    o->flags = data[12];
    o->channel = data[13];
    o->next_hop = data[14];
    o->relay_node = data[15];
    o->hop_limit = o->flags & 0x07;
    o->want_ack = (o->flags & 0x08) != 0;
    o->via_mqtt = (o->flags & 0x10) != 0;
    o->hop_start = (o->flags & 0xE0) >> 5;
    const int pl = len - 16;
    memcpy(o->buf, data + 16, (size_t)pl);
    o->payload = o->buf;
    o->payload_len = pl;
    if (c->psk_len == 16 && o->channel == mesh_channel_hash(c->channel_name, c->psk, c->psk_len)) {
        mesh_aes_ctr(c->psk, o->from, o->id, o->buf, pl);
        if (parse_data(o, o->buf, pl)) o->decrypted = true;
        else {
            /* not ours after all (another channel with the same hash, or a corrupt
             * packet that passed the CRC by chance): show the cipher text */
            o->undecodable = true;
            memcpy(o->buf, data + 16, (size_t)pl);
            o->payload = o->buf;
            o->payload_len = pl;
            o->portnum = -1;
            o->portname = "";
            o->text[0] = 0;
            o->has_pos = o->has_user = o->has_dev = o->has_env = false;
        }
    }
    summarise(o);
    return true;
}

/* ------------------------------------------------------------------ receiver */

void mesh_rx_set_preset(mesh_rx_cfg_t *c, mesh_preset_t p)
{
    static const struct { int sf, bw, cr; const char *name; } t[] = {
        { 11, 250000, 1, "LongFast" },
        { 12, 125000, 4, "LongSlow" },
        { 11, 125000, 4, "LongModerate" },
        { 10, 250000, 1, "MediumSlow" },
        {  9, 250000, 1, "MediumFast" },
        {  8, 250000, 1, "ShortSlow" },
        {  7, 250000, 1, "ShortFast" },
    };
    if ((unsigned)p >= sizeof t / sizeof t[0]) p = MESH_PRESET_LONG_FAST;
    c->phy.sf = t[p].sf;
    c->phy.bw_hz = t[p].bw;
    c->phy.cr = t[p].cr;
    c->phy.ldro = -1;
    snprintf(c->channel_name, sizeof c->channel_name, "%s", t[p].name);
}

void mesh_rx_default_cfg(mesh_rx_cfg_t *c)
{
    memset(c, 0, sizeof *c);
    lora_rx_default_cfg(&c->phy);
    c->phy.sync_word = 0x2B;
    c->phy.preamble_len = 16;
    memcpy(c->psk, mesh_default_psk, 16);
    c->psk_len = 16;
    mesh_rx_set_preset(c, MESH_PRESET_LONG_FAST);
}

static void on_lora(const lora_pkt_t *p, void *user)
{
    mesh_rx_t *rx = user;
    mesh_pkt_t *o = &rx->pkt;
    if (!mesh_parse(&rx->c, p->data, p->len, o)) return;
    o->sf = p->sf;
    o->bw_hz = p->bw_hz;
    o->cr = p->cr;
    o->level_dbfs = p->level_dbfs;
    o->snr_db = p->snr_db;
    o->cfo_hz = p->cfo_hz;
    o->drift_ppm = p->drift_ppm;
    if (rx->cb) rx->cb(o, rx->user);
}

mesh_rx_t *mesh_rx_create(const mesh_rx_cfg_t *c, mesh_rx_cb cb, void *user)
{
    mesh_rx_t *rx = calloc(1, sizeof *rx);
    if (!rx) return NULL;
    rx->c = *c;
    rx->c.channel_name[sizeof rx->c.channel_name - 1] = 0;
    rx->cb = cb;
    rx->user = user;
    rx->phy = lora_rx_create(&c->phy, on_lora, rx);
    if (!rx->phy) { free(rx); return NULL; }
    return rx;
}

void mesh_rx_destroy(mesh_rx_t *rx)
{
    if (!rx) return;
    lora_rx_destroy(rx->phy);
    free(rx);
}

size_t mesh_rx_mem_bytes(const mesh_rx_t *rx) { return rx ? sizeof *rx + lora_rx_mem_bytes(rx->phy) : 0; }
void mesh_rx_process(mesh_rx_t *rx, const int16_t *iq, size_t n) { lora_rx_process(rx->phy, iq, n); }
lora_rx_t *mesh_rx_phy(mesh_rx_t *rx) { return rx->phy; }

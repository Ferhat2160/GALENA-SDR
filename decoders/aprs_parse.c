/* aprs_parse.c — AX.25 frame + APRS information field parser (see aprs_rx.h).
 *
 * Formats from the APRS Protocol Reference 1.0.1 (APRS101.pdf) chapters 6-14
 * (positions, compressed positions, Mic-E, objects, items, messages, status)
 * and the 1.1 addendum (Mic-E altitude "xxx}"). Written fresh. Portable C11,
 * no allocation, no static state. GPLv3.
 */
#include "aprs_rx.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------ CRC */

uint16_t aprs_crc16(const uint8_t *p, size_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= *p++;
        for (int k = 0; k < 8; ++k) crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
    }
    return (uint16_t)~crc;
}

/* ------------------------------------------------------------ AX.25 layer */

/* Number of addresses (2..10) or 0 if the address field is invalid. */
static int addr_count(const uint8_t *f, size_t n)
{
    for (int a = 0; a < 10; ++a) {
        if ((size_t)(a + 1) * 7 > n) return 0;
        const uint8_t *p = f + 7 * a;
        bool space = false;
        for (int i = 0; i < 6; ++i) {
            if (p[i] & 1) return 0;                          /* extension bit only in the SSID byte */
            char c = (char)(p[i] >> 1);
            if (c == ' ') { if (i == 0) return 0; space = true; continue; }
            if (space) return 0;                             /* embedded space */
            if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return 0;
        }
        if (p[6] & 1) return a + 1 >= 2 ? a + 1 : 0;
    }
    return 0;
}

bool aprs_ax25_addr_ok(const uint8_t *f, size_t n)
{
    int na = addr_count(f, n);
    return na >= 2 && (size_t)na * 7 + 1 <= n;              /* + control byte */
}

static void addr_str(const uint8_t *p, char *out)          /* out >= 10 */
{
    int k = 0;
    for (int i = 0; i < 6; ++i) {
        char c = (char)(p[i] >> 1);
        if (c != ' ') out[k++] = c;
    }
    int ssid = (p[6] >> 1) & 0x0F;
    if (ssid) k += sprintf(out + k, "-%d", ssid);
    out[k] = 0;
}

static bool is_mice_dti(uint8_t c) { return c == '`' || c == '\'' || c == 0x1C || c == 0x1D; }

bool aprs_frame_sane(const uint8_t *f, size_t n)
{
    int na = addr_count(f, n);
    if (na < 2) return false;
    size_t h = (size_t)na * 7;
    if (n < h + 3 || f[h] != 0x03 || f[h + 1] != 0xF0) return false;
    const uint8_t *info = f + h + 2;
    size_t ni = n - h - 2;
    if (!strchr("!=/@`'>:;)_T$}<?{#*[%+", info[0]) && info[0] != 0x1C && info[0] != 0x1D) return false;
    bool mice = is_mice_dti(info[0]);
    for (size_t i = 0; i < ni; ++i) {
        uint8_t c = info[i];
        if (mice && i < 9) { if (c < 0x1C || c > 0x7F) return false; continue; }
        if (c == '\r' || c == '\n') continue;
        if (c < 0x20 || c > 0x7E) return false;
    }
    return true;
}

/* ------------------------------------------------------------- helpers */

static void copy_text(char *dst, size_t cap, const uint8_t *s, size_t n)
{
    size_t k = 0;
    for (size_t i = 0; i < n && k + 1 < cap; ++i) {
        uint8_t c = s[i];
        if (c == '\r' || c == '\n') break;
        dst[k++] = (c >= 0x20 && c <= 0x7E) ? (char)c : '.';
    }
    while (k > 0 && dst[k - 1] == ' ') k--;
    dst[k] = 0;
}

static bool isdig(uint8_t c) { return c >= '0' && c <= '9'; }

static int b91(const uint8_t *p, int n)                    /* base-91, or -1 */
{
    int v = 0;
    for (int i = 0; i < n; ++i) {
        if (p[i] < 33 || p[i] > 123) return -1;
        v = v * 91 + (p[i] - 33);
    }
    return v;
}

static bool sym_table_ok(uint8_t c)
{
    return c == '/' || c == '\\' || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || (c >= 'a' && c <= 'j');
}

/* Remove "/A=nnnnnn" from the comment, set alt_m. */
static void take_altitude(aprs_packet_t *pkt)
{
    char *a = strstr(pkt->comment, "/A=");
    if (!a) return;
    char *d = a + 3;
    int i = 0;
    if (d[0] == '-') i = 1;
    for (; i < 6; ++i) if (!isdig((uint8_t)d[i])) return;
    long ft = 0;
    for (i = d[0] == '-' ? 1 : 0; i < 6; ++i) ft = ft * 10 + (d[i] - '0');
    if (d[0] == '-') ft = -ft;
    pkt->alt_m = (float)(ft * 0.3048);
    memmove(a, a + 9, strlen(a + 9) + 1);
    size_t l = strlen(pkt->comment);
    while (l > 0 && pkt->comment[l - 1] == ' ') pkt->comment[--l] = 0;
}

/* "ddd/sss" course/speed data extension at the start of s (7 chars). */
static bool take_cse_spd(const uint8_t *s, size_t n, aprs_packet_t *pkt)
{
    if (n < 7 || s[3] != '/') return false;
    for (int i = 0; i < 7; ++i) if (i != 3 && !isdig(s[i])) return false;
    int cse = (s[0] - '0') * 100 + (s[1] - '0') * 10 + (s[2] - '0');
    int spd = (s[4] - '0') * 100 + (s[5] - '0') * 10 + (s[6] - '0');
    if (cse > 360) return false;
    pkt->course_deg = (float)cse;
    pkt->speed_kmh = (float)(spd * 1.852);
    return true;
}

/* Uncompressed lat "DDMM.mmN" -> degrees; counts ambiguity spaces. */
static bool parse_lat(const uint8_t *s, double *lat, int *amb)
{
    char b[8];
    int sp = 0;
    static const int pos[4] = { 6, 5, 3, 2 };               /* ambiguity order */
    for (int i = 0; i < 7; ++i) b[i] = (char)s[i];
    if (b[4] != '.' || (s[7] != 'N' && s[7] != 'S')) return false;
    for (int k = 0; k < 4; ++k) if (b[pos[k]] == ' ') { sp = k + 1; b[pos[k]] = '0'; }
    for (int i = 0; i < 7; ++i) if (i != 4 && !isdig((uint8_t)b[i])) return false;
    int deg = (b[0] - '0') * 10 + (b[1] - '0');
    double min = (b[2] - '0') * 10 + (b[3] - '0') + (b[5] - '0') / 10.0 + (b[6] - '0') / 100.0;
    if (deg > 90 || min >= 60.0) return false;
    *amb = sp;
    *lat = deg + min / 60.0;
    if (s[7] == 'S') *lat = -*lat;
    return true;
}

static bool parse_lon(const uint8_t *s, double *lon)
{
    char b[8];
    for (int i = 0; i < 8; ++i) b[i] = s[i] == ' ' ? '0' : (char)s[i];
    if (b[5] != '.' || (s[8] != 'E' && s[8] != 'W')) return false;
    for (int i = 0; i < 8; ++i) if (i != 5 && !isdig((uint8_t)b[i])) return false;
    int deg = (b[0] - '0') * 100 + (b[1] - '0') * 10 + (b[2] - '0');
    double min = (b[3] - '0') * 10 + (b[4] - '0') + (b[6] - '0') / 10.0 + (b[7] - '0') / 100.0;
    if (deg > 180 || min >= 60.0) return false;
    *lon = deg + min / 60.0;
    if (s[8] == 'W') *lon = -*lon;
    return true;
}

static const double amb_half_min[5] = { 0, 0.05, 0.5, 5.0, 30.0 };  /* half the box, minutes */

/* Position (uncompressed or compressed) at s; returns bytes consumed (0 = none).
 * Also takes the course/speed extension of an uncompressed position. */
static size_t parse_position(const uint8_t *s, size_t n, aprs_packet_t *pkt)
{
    if (n >= 19 && (isdig(s[0]) || s[0] == ' ')) {
        double lat, lon;
        int amb;
        if (!parse_lat(s, &lat, &amb) || !sym_table_ok(s[8]) || !parse_lon(s + 9, &lon)) return 0;
        if (amb) {                                           /* centre of the ambiguity box */
            double h = amb_half_min[amb] / 60.0;
            lat += lat < 0 ? -h : h;
            lon += lon < 0 ? -h : h;
        }
        pkt->have_pos = true;
        pkt->ambiguity = (uint8_t)amb;
        pkt->lat = lat; pkt->lon = lon;
        pkt->sym_table = (char)s[8]; pkt->sym_code = (char)s[18];
        size_t used = 19;
        if (take_cse_spd(s + 19, n - 19, pkt)) used += 7;
        return used;
    }
    if (n >= 13 && sym_table_ok(s[0]) && !isdig(s[0])) {
        int y = b91(s + 1, 4), x = b91(s + 5, 4);
        if (y < 0 || x < 0) return 0;
        double lat = 90.0 - (double)y / 380926.0, lon = -180.0 + (double)x / 190463.0;
        if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return 0;
        pkt->have_pos = true;
        pkt->compressed = true;
        pkt->lat = lat; pkt->lon = lon;
        pkt->sym_table = (char)s[0]; pkt->sym_code = (char)s[9];
        uint8_t c = s[10], sp = s[11], t = s[12];
        if (c != ' ' && t >= 33 && sp >= 33) {
            if ((((t - 33) >> 3) & 3) == 2) {                /* GGA source: cs = altitude */
                int cs = (c - 33) * 91 + (sp - 33);
                pkt->alt_m = (float)(pow(1.002, cs) * 0.3048);
            } else if (c >= '!' && c <= 'z') {               /* course / speed */
                pkt->course_deg = (float)((c - 33) * 4);
                pkt->speed_kmh = (float)((pow(1.08, sp - 33) - 1.0) * 1.852);
            }                                                /* '{' = radio range: ignored */
        }
        return 13;
    }
    return 0;
}

static size_t take_timestamp(const uint8_t *s, size_t n, aprs_packet_t *pkt)
{
    if (n < 7) return 0;
    for (int i = 0; i < 6; ++i) if (!isdig(s[i])) return 0;
    if (s[6] != 'z' && s[6] != 'h' && s[6] != '/') return 0;
    memcpy(pkt->timestamp, s, 7);
    pkt->timestamp[7] = 0;
    return 7;
}

/* ----------------------------------------------------------------- Mic-E */

static const char *const mice_std[8] = { "Emergency", "Priority", "Special", "Committed",
                                         "Returning", "In Service", "En Route", "Off Duty" };
static const char *const mice_cust[8] = { "Emergency", "Custom-6", "Custom-5", "Custom-4",
                                          "Custom-3", "Custom-2", "Custom-1", "Custom-0" };

/* digit (0..9 or -1 for a space), message bit, custom flag, N/+100/W flag */
static bool mice_dest_char(char c, int *dig, int *bit, int *cust, int *flag)
{
    *bit = 0; *cust = 0; *flag = 0;
    if (c >= '0' && c <= '9') { *dig = c - '0'; return true; }
    if (c >= 'A' && c <= 'J') { *dig = c - 'A'; *bit = 1; *cust = 1; return true; }
    if (c == 'K') { *dig = -1; *bit = 1; *cust = 1; return true; }
    if (c == 'L') { *dig = -1; return true; }
    if (c >= 'P' && c <= 'Y') { *dig = c - 'P'; *bit = 1; *flag = 1; return true; }
    if (c == 'Z') { *dig = -1; *bit = 1; *flag = 1; return true; }
    return false;
}

static void parse_mice(const char *dest, const uint8_t *s, size_t n, aprs_packet_t *pkt)
{
    pkt->type = APRS_T_MICE;
    if (n < 9 || strlen(dest) < 6) return;
    int d[6], bit[6], cust[6], flag[6], amb = 0;
    for (int i = 0; i < 6; ++i)
        if (!mice_dest_char(dest[i], &d[i], &bit[i], &cust[i], &flag[i])
            || (i >= 3 && cust[i])) return;              /* A-K only in the message-bit places 1-3 */
    for (int i = 0; i < 6; ++i) if (d[i] < 0) { d[i] = 0; amb++; }
    double lat = (d[0] * 10 + d[1]) + ((d[2] * 10 + d[3]) + d[4] / 10.0 + d[5] / 100.0) / 60.0;
    if (amb > 4) amb = 4;
    lat += amb_half_min[amb] / 60.0;
    if (!flag[3]) lat = -lat;                               /* 0-9/L: South */

    for (int i = 1; i <= 6; ++i) if (s[i] < 28 || s[i] > 127) return;
    int lond = s[1] - 28;
    if (flag[4]) lond += 100;
    if (lond >= 180 && lond <= 189) lond -= 80;
    else if (lond >= 190 && lond <= 199) lond -= 190;
    int lonm = s[2] - 28;
    if (lonm >= 60) lonm -= 60;
    int lonh = s[3] - 28;
    if (lond > 180 || lonm > 59 || lonh > 99 || lat > 90.0 || lat < -90.0) return;
    double lon = lond + (lonm + lonh / 100.0 + amb_half_min[amb]) / 60.0;
    if (flag[5]) lon = -lon;                                /* P-Z: West */

    int sp = s[4] - 28, dc = s[5] - 28, se = s[6] - 28;
    int spd = sp * 10 + dc / 10;
    if (spd >= 800) spd -= 800;
    int cse = (dc % 10) * 100 + se;
    if (cse >= 400) cse -= 400;

    pkt->have_pos = true;
    pkt->compressed = true;
    pkt->ambiguity = (uint8_t)amb;
    pkt->lat = lat; pkt->lon = lon;
    pkt->speed_kmh = (float)(spd * 1.852);
    pkt->course_deg = (float)cse;
    pkt->sym_code = (char)s[7];
    pkt->sym_table = (char)s[8];

    int a = bit[0] << 2 | bit[1] << 1 | bit[2];
    int nc = cust[0] + cust[1] + cust[2], ns = 0;
    for (int i = 0; i < 3; ++i) ns += bit[i] && !cust[i];
    pkt->mice_msg = (nc && ns) ? "Unknown" : nc ? mice_cust[a] : mice_std[a];

    size_t k = 9;
    if (k < n && (s[k] == '>' || s[k] == ']' || s[k] == '`' || s[k] == '\'')) k++;
    if (k + 4 <= n && s[k + 3] == '}') {
        int v = b91(s + k, 3);
        if (v >= 0) { pkt->alt_m = (float)(v - 10000); k += 4; }
    }
    copy_text(pkt->comment, sizeof pkt->comment, s + k, n - k);
}

/* --------------------------------------------------------- info field */

void aprs_parse_info(const char *dest, const uint8_t *s, size_t n, aprs_packet_t *pkt)
{
    pkt->type = APRS_T_NONE;
    pkt->have_pos = false;
    pkt->lat = pkt->lon = NAN;
    pkt->alt_m = pkt->speed_kmh = pkt->course_deg = NAN;
    pkt->comment[0] = pkt->name[0] = pkt->timestamp[0] = 0;
    pkt->sym_table = pkt->sym_code = 0;
    pkt->mice_msg = NULL;
    pkt->compressed = pkt->messaging = pkt->killed = false;
    pkt->ambiguity = 0;
    pkt->dti = n ? (char)s[0] : 0;
    if (!n) return;

    size_t k = 1, used;
    switch (s[0]) {
    case '!': case '=': case '/': case '@':
        pkt->type = APRS_T_POSITION;
        pkt->messaging = s[0] == '=' || s[0] == '@';
        if (s[0] == '/' || s[0] == '@') k += take_timestamp(s + 1, n - 1, pkt);
        used = parse_position(s + k, n - k, pkt);
        k += used;
        copy_text(pkt->comment, sizeof pkt->comment, s + k, n - k);
        take_altitude(pkt);
        return;
    case '`': case '\'': case 0x1C: case 0x1D:
        parse_mice(dest, s, n, pkt);
        take_altitude(pkt);
        return;
    case '>':
        pkt->type = APRS_T_STATUS;
        if (n >= 8 && s[7] == 'z') k += take_timestamp(s + 1, n - 1, pkt);
        copy_text(pkt->comment, sizeof pkt->comment, s + k, n - k);
        return;
    case ':':
        pkt->type = APRS_T_MESSAGE;
        if (n >= 11 && s[10] == ':') {
            copy_text(pkt->name, sizeof pkt->name, s + 1, 9);
            copy_text(pkt->comment, sizeof pkt->comment, s + 11, n - 11);
        } else {
            copy_text(pkt->comment, sizeof pkt->comment, s + 1, n - 1);
        }
        return;
    case ';':
        pkt->type = APRS_T_OBJECT;
        if (n < 18 || (s[10] != '*' && s[10] != '_')) { copy_text(pkt->comment, sizeof pkt->comment, s + 1, n - 1); return; }
        copy_text(pkt->name, sizeof pkt->name, s + 1, 9);
        pkt->killed = s[10] == '_';
        k = 11 + take_timestamp(s + 11, n - 11, pkt);
        k += parse_position(s + k, n - k, pkt);
        copy_text(pkt->comment, sizeof pkt->comment, s + k, n - k);
        take_altitude(pkt);
        return;
    case ')': {
        pkt->type = APRS_T_ITEM;
        size_t e = 1;
        while (e < n && e <= 10 && s[e] != '!' && s[e] != '_') e++;
        if (e >= n || e < 4 || e > 10) { copy_text(pkt->comment, sizeof pkt->comment, s + 1, n - 1); return; }
        copy_text(pkt->name, sizeof pkt->name, s + 1, e - 1);
        pkt->killed = s[e] == '_';
        k = e + 1;
        k += parse_position(s + k, n - k, pkt);
        copy_text(pkt->comment, sizeof pkt->comment, s + k, n - k);
        take_altitude(pkt);
        return;
    }
    case '_': pkt->type = APRS_T_WEATHER; break;
    case '$': pkt->type = APRS_T_NMEA; k = 0; break;
    case '}': pkt->type = APRS_T_THIRDPARTY; break;
    case 'T':
        if (n > 1 && s[1] == '#') { pkt->type = APRS_T_TELEMETRY; break; }
        /* fall through */
    default: {
        /* APRS101 ch. 5: a '!' within the first 40 characters still marks a position */
        pkt->type = APRS_T_OTHER;
        for (size_t i = 1; i < n && i < 40; ++i)
            if (s[i] == '!') {
                size_t u = parse_position(s + i + 1, n - i - 1, pkt);
                if (u) {
                    pkt->type = APRS_T_POSITION;
                    k = i + 1 + u;
                    copy_text(pkt->comment, sizeof pkt->comment, s + k, n - k);
                    take_altitude(pkt);
                    return;
                }
                break;
            }
        k = 0;
        break;
    }
    }
    copy_text(pkt->comment, sizeof pkt->comment, s + k, n - k);
}

/* ------------------------------------------------------------ whole frame */

static void mon_put(char *m, size_t *k, const char *s)
{
    while (*s && *k + 1 < sizeof ((aprs_packet_t *)0)->monitor) m[(*k)++] = *s++;
    m[*k] = 0;
}

bool aprs_parse_frame(const uint8_t *f, size_t n, aprs_packet_t *pkt)
{
    pkt->src[0] = pkt->dest[0] = pkt->path[0] = pkt->monitor[0] = pkt->info[0] = 0;
    pkt->n_digis = 0;
    pkt->info_len = 0;
    pkt->frame_len = (uint16_t)n;
    pkt->ctl = pkt->pid = 0;
    aprs_parse_info("", f, 0, pkt);                          /* clears the APRS fields */
    int na = addr_count(f, n);
    if (na < 2 || (size_t)na * 7 + 1 > n) return false;

    addr_str(f, pkt->dest);                                  /* AX.25: destination first */
    addr_str(f + 7, pkt->src);
    int last_h = -1;
    for (int a = 2; a < na; ++a) if (f[7 * a + 6] & 0x80) last_h = a;
    size_t pk = 0;
    for (int a = 2; a < na; ++a) {
        char c[12];
        addr_str(f + 7 * a, c);
        if (a == last_h) strcat(c, "*");
        size_t l = strlen(c);
        if (pk + l + 2 > sizeof pkt->path) break;
        if (pk) pkt->path[pk++] = ',';
        memcpy(pkt->path + pk, c, l + 1);
        pk += l;
    }
    pkt->n_digis = (uint8_t)(na - 2);

    size_t h = (size_t)na * 7;
    pkt->ctl = f[h];
    const uint8_t *info = NULL;
    size_t ni = 0;
    bool ui = pkt->ctl == 0x03 && n >= h + 2 && f[h + 1] == 0xF0;
    if (n >= h + 2 && (pkt->ctl & 0xEF) == 0x03) pkt->pid = f[h + 1];
    if (ui) { info = f + h + 2; ni = n - h - 2; }
    else if ((pkt->ctl & 0xEF) == 0x03 && n > h + 2) { info = f + h + 2; ni = n - h - 2; }  /* UI, other PID */
    pkt->info_len = (uint16_t)ni;
    for (size_t i = 0; i < ni && i + 1 < sizeof pkt->info; ++i) {
        uint8_t c = info[i];
        pkt->info[i] = (c >= 0x20 && c <= 0x7E) ? (char)c : '.';
        pkt->info[i + 1] = 0;
    }

    size_t mk = 0;
    mon_put(pkt->monitor, &mk, pkt->src);
    mon_put(pkt->monitor, &mk, ">");
    mon_put(pkt->monitor, &mk, pkt->dest);
    if (pkt->path[0]) { mon_put(pkt->monitor, &mk, ","); mon_put(pkt->monitor, &mk, pkt->path); }
    mon_put(pkt->monitor, &mk, ":");
    for (size_t i = 0; i < ni; ++i) {
        char c[8];
        uint8_t b = info[i];
        if (b >= 0x20 && b <= 0x7E) { c[0] = (char)b; c[1] = 0; }
        else if ((b == '\r' || b == '\n') && i + 1 >= ni - 1) break;  /* trailing CR/LF */
        else snprintf(c, sizeof c, "<0x%02x>", b);
        mon_put(pkt->monitor, &mk, c);
    }

    if (ui) aprs_parse_info(pkt->dest, info, ni, pkt);
    else pkt->type = APRS_T_AX25;
    return true;
}

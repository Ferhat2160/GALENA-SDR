/* usb_audio.c — USB Audio Class 1 streams, as stock offers them (findings §13):
 * a "Radio Receiver" input terminal (0x0710) to USB streaming, alt setting 1 =
 * streaming, 16-bit PCM, one fixed rate per stream. Ours:
 *   interface 5: demodulated audio (what the speaker plays), 16 kHz mono, EP 0x85
 *                (stock: 40 kHz; our audio path runs at 16 kHz)
 *   interface 6: raw I/Q at Fs = 160 kHz, 2 channels (L = Q, R = I as the codec
 *                delivers them, same as stock's I/Q stream), EP 0x86
 * Stock's third function (audio OUT to the radio) is not offered.
 *
 * Asynchronous isochronous IN: the SAI clock is not locked to USB SOF, so each
 * packet carries nominal +-1 frames depending on the ring fill (hosts accept
 * this for async IN endpoints).
 *
 * TEST BOOT ONLY (decision for the overnight build): the USB layout changes only
 * after the console `usbaudio` command, for one boot (flag in RTC BKP1R, cleared
 * at boot), with the independent watchdog running (as on every boot). Any reset - including the
 * watchdog after a hang - returns to the normal two-port layout. */
#include "hal.h"
#include "tusb.h"
#include "device/usbd_pvt.h"
#include <string.h>

#define USBA_MAGIC 0x55424155u                   /* "UABU" */
bool g_usb_audio;                                /* this boot exposes the audio function */

/* ---------------------------------------------------------------- rings */
#define IQ_RING  4096u                           /* frames (stereo int16 pairs packed in u32) */
#define AU_RING  1024u                           /* mono int16 */
#define AXI __attribute__((section(".axisram")))       /* DTCM is reserved for stack + hot state */
AXI static uint32_t s_iq[IQ_RING];
AXI static int16_t  s_au[AU_RING];
static volatile uint32_t s_iq_w, s_iq_r, s_au_w, s_au_r;
static volatile bool s_iq_on, s_au_on;
static volatile uint32_t s_iq_under, s_au_under, s_iq_over, s_au_over;

void usb_audio_push(const int16_t *lr, uint32_t frames, const float *audio, uint32_t n)
{
    if (!g_usb_audio) return;
    if (s_iq_on) {
        uint32_t w = s_iq_w;
        if (IQ_RING - (w - s_iq_r) < frames) s_iq_over++;
        else { for (uint32_t i = 0; i < frames; ++i) { uint32_t v; memcpy(&v, &lr[2 * i], 4); s_iq[(w + i) % IQ_RING] = v; } s_iq_w = w + frames; }
    }
    if (s_au_on) {
        uint32_t w = s_au_w;
        if (AU_RING - (w - s_au_r) < n) s_au_over++;
        else {
            for (uint32_t i = 0; i < n; ++i) {
                float v = audio[i] * 32767.0f;
                s_au[(w + i) % AU_RING] = (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : v);
            }
            s_au_w = w + n;
        }
    }
}

/* ---------------------------------------------------------------- descriptors */
#define ITF_AC   4
#define ITF_AU   5
#define ITF_IQ   6
#define EP_AU    0x85
#define EP_IQ    0x86
#define AU_FS    16000u
#define IQ_FS    160000u
#define AU_MAXP  ((AU_FS / 1000u + 1u) * 2u)            /* 34 */
#define IQ_MAXP  ((IQ_FS / 1000u + 1u) * 4u)            /* 644 */
#define AC_CS_LEN (10 + 12 + 9 + 12 + 9)

#define U16(x) (uint8_t)((x) & 0xff), (uint8_t)((x) >> 8)
#define U24(x) (uint8_t)((x) & 0xff), (uint8_t)(((x) >> 8) & 0xff), (uint8_t)((x) >> 16)

#define AS_ITF(itf, ch, fs, ep, maxp, tlink, istr) \
    9, TUSB_DESC_INTERFACE, itf, 0, 0, 1, 2, 0, istr,                     /* alt 0: idle */ \
    9, TUSB_DESC_INTERFACE, itf, 1, 1, 1, 2, 0, istr,                     /* alt 1: streaming */ \
    7, 0x24, 0x01, tlink, 1, U16(0x0001),                                 /* AS general: PCM */ \
    11, 0x24, 0x02, 0x01, ch, 2, 16, 1, U24(fs),                          /* format type I */ \
    9, TUSB_DESC_ENDPOINT, ep, 0x05, U16(maxp), 1, 0, 0,                  /* ISO async IN */ \
    7, 0x25, 0x01, 0x00, 0x00, U16(0)                                     /* CS endpoint */

const uint8_t usb_audio_desc[] = {
    8, TUSB_DESC_INTERFACE_ASSOCIATION, ITF_AC, 3, 1, 0, 0, 0,
    9, TUSB_DESC_INTERFACE, ITF_AC, 0, 0, 1, 1, 0, 6,
    10, 0x24, 0x01, U16(0x0100), U16(AC_CS_LEN), 2, ITF_AU, ITF_IQ,       /* AC header */
    12, 0x24, 0x02, 1, U16(0x0710), 0, 1, U16(0x0000), 0, 0,             /* IT 1: radio receiver, mono */
    9, 0x24, 0x03, 2, U16(0x0101), 0, 1, 0,                               /* OT 2: USB streaming */
    12, 0x24, 0x02, 3, U16(0x0710), 0, 2, U16(0x0003), 0, 0,             /* IT 3: radio receiver, I/Q */
    9, 0x24, 0x03, 4, U16(0x0101), 0, 3, 0,                               /* OT 4 */
    AS_ITF(ITF_AU, 1, AU_FS, EP_AU, AU_MAXP, 2, 7),
    AS_ITF(ITF_IQ, 2, IQ_FS, EP_IQ, IQ_MAXP, 4, 8),
};
const uint16_t usb_audio_desc_len = sizeof usb_audio_desc;

/* ---------------------------------------------------------------- class driver */
static uint8_t s_alt[3];
AXI static uint32_t s_iqbuf[2][IQ_FS / 1000u + 1u];
AXI static int16_t  s_aubuf[2][AU_FS / 1000u + 1u];
static uint8_t  s_iqsel, s_ausel;
static const tusb_desc_endpoint_t *s_ep_au, *s_ep_iq;

static uint16_t take(bool iq)
{
    if (iq) {
        uint32_t avail = s_iq_w - s_iq_r, n = IQ_FS / 1000u;
        if (avail > 4u * n + n / 2) n++;                   /* fill above 4.5 ms: drain faster */
        else if (avail < 3u * n + n / 2 && avail >= n - 1) n--;
        if (avail < n) { s_iq_under++; n = avail; }
        uint32_t *b = s_iqbuf[s_iqsel], r = s_iq_r;
        for (uint32_t i = 0; i < n; ++i) b[i] = s_iq[(r + i) % IQ_RING];
        s_iq_r = r + n;
        return (uint16_t)(n * 4u);
    }
    uint32_t avail = s_au_w - s_au_r, n = AU_FS / 1000u;
    if (avail > 4u * n + n / 2) n++;
    else if (avail < 3u * n + n / 2 && avail >= n - 1) n--;
    if (avail < n) { s_au_under++; n = avail; }
    int16_t *b = s_aubuf[s_ausel]; uint32_t r = s_au_r;
    for (uint32_t i = 0; i < n; ++i) b[i] = s_au[(r + i) % AU_RING];
    s_au_r = r + n;
    return (uint16_t)(n * 2u);
}

static void send(uint8_t rhport, bool iq, bool isr)
{
    uint16_t len = take(iq);
    if (iq) { usbd_edpt_xfer(rhport, EP_IQ, (uint8_t *)s_iqbuf[s_iqsel], len, isr); s_iqsel ^= 1; }
    else    { usbd_edpt_xfer(rhport, EP_AU, (uint8_t *)s_aubuf[s_ausel], len, isr); s_ausel ^= 1; }
}

static void ua_init(void) {}
static bool ua_deinit(void) { return true; }
static void ua_reset(uint8_t rhport) { (void)rhport; memset(s_alt, 0, sizeof s_alt); s_iq_on = s_au_on = false; }

static uint16_t ua_open(uint8_t rhport, const tusb_desc_interface_t *itf, uint16_t max_len)
{
    if (!g_usb_audio || itf->bInterfaceClass != TUSB_CLASS_AUDIO || itf->bInterfaceSubClass != 1) return 0;
    const uint8_t *p = (const uint8_t *)itf, *end = p + max_len;
    uint16_t len = 0;
    while (p < end) {                                  /* AC + both AS interfaces, all alt settings */
        if (tu_desc_type(p) == TUSB_DESC_INTERFACE_ASSOCIATION) break;
        if (tu_desc_type(p) == TUSB_DESC_INTERFACE && ((const tusb_desc_interface_t *)p)->bInterfaceClass != TUSB_CLASS_AUDIO) break;
        if (tu_desc_type(p) == TUSB_DESC_ENDPOINT) {
            const tusb_desc_endpoint_t *ep = (const tusb_desc_endpoint_t *)p;
            if (ep->bEndpointAddress == EP_AU) { s_ep_au = ep; TU_ASSERT(usbd_edpt_iso_alloc(rhport, EP_AU, AU_MAXP), 0); }
            if (ep->bEndpointAddress == EP_IQ) { s_ep_iq = ep; TU_ASSERT(usbd_edpt_iso_alloc(rhport, EP_IQ, IQ_MAXP), 0); }
        }
        len = (uint16_t)(len + tu_desc_len(p));
        p = tu_desc_next(p);
    }
    return len;
}

static bool ua_control(uint8_t rhport, uint8_t stage, const tusb_control_request_t *req)
{
    if (stage != CONTROL_STAGE_SETUP) return true;
    if (req->bmRequestType_bit.type != TUSB_REQ_TYPE_STANDARD || req->bmRequestType_bit.recipient != TUSB_REQ_RCPT_INTERFACE)
        return false;                                   /* no class controls: stall */
    uint8_t itf = (uint8_t)tu_u16_low(req->wIndex);
    if (itf < ITF_AC || itf > ITF_IQ) return false;
    if (req->bRequest == TUSB_REQ_GET_INTERFACE) return tud_control_xfer(rhport, req, &s_alt[itf - ITF_AC], 1);
    if (req->bRequest != TUSB_REQ_SET_INTERFACE) return false;
    uint8_t alt = (uint8_t)tu_u16_low(req->wValue);
    s_alt[itf - ITF_AC] = alt;
    if (itf == ITF_AU || itf == ITF_IQ) {
        bool iq = itf == ITF_IQ;
        uint8_t ep = iq ? EP_IQ : EP_AU;
        if (alt == 1 && (iq ? s_iq_on : s_au_on)) {
            /* already streaming: the ISR chain owns send(); starting a second
             * chain here would race it */
        } else if (alt == 1) {
            TU_ASSERT(usbd_edpt_iso_activate(rhport, iq ? s_ep_iq : s_ep_au));
            if (iq) { s_iq_r = s_iq_w; s_iq_on = true; } else { s_au_r = s_au_w; s_au_on = true; }
            send(rhport, iq, false);                    /* first (empty) packet starts the chain */
        } else {
            if (iq) s_iq_on = false; else s_au_on = false;
            usbd_edpt_close(rhport, ep);
        }
    }
    return tud_control_status(rhport, req);
}

static bool ua_xfer_isr(uint8_t rhport, uint8_t ep, xfer_result_t r, uint32_t n)
{
    (void)r; (void)n;
    if (ep == EP_IQ && s_iq_on) { send(rhport, true, true); return true; }
    if (ep == EP_AU && s_au_on) { send(rhport, false, true); return true; }
    return true;
}
static bool ua_xfer_cb(uint8_t rhport, uint8_t ep, xfer_result_t r, uint32_t n) { (void)rhport; (void)ep; (void)r; (void)n; return true; }

static const usbd_class_driver_t s_drv = {
    .name = "UAC1", .init = ua_init, .deinit = ua_deinit, .reset = ua_reset, .open = ua_open,
    .control_xfer_cb = ua_control, .xfer_cb = ua_xfer_cb, .xfer_isr = ua_xfer_isr, .sof = NULL,
};

const usbd_class_driver_t *usbd_app_driver_get_cb(uint8_t *count)
{
    *count = g_usb_audio ? 1 : 0;
    return g_usb_audio ? &s_drv : NULL;
}

/* ---------------------------------------------------------------- test boot */
static void bkp(void) { RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN; PWR->CR1 |= PWR_CR1_DBP; }

void usb_audio_boot_check(void)
{
    bkp();
    if (RTC->BKP1R != USBA_MAGIC) return;
    RTC->BKP1R = 0;                                    /* one boot only */
    g_usb_audio = true;
    /* the watchdog runs on every boot now (hal/fault.c) */
}

void usb_audio_enable(void) { g_usb_audio = true; }   /* saved setting: before usb_init, no watchdog */


void usb_audio_test_reboot(void)
{
    bkp();
    RTC->BKP1R = USBA_MAGIC;
    __DSB();
    NVIC_SystemReset();
}

void usb_audio_stats(uint32_t *iq_under, uint32_t *iq_over, uint32_t *au_under, uint32_t *au_over, bool *iq_on, bool *au_on)
{
    *iq_under = s_iq_under; *iq_over = s_iq_over; *au_under = s_au_under; *au_over = s_au_over;
    *iq_on = s_iq_on; *au_on = s_au_on;
}

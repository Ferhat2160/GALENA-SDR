/* usb_desc.c — USB descriptors for the open firmware: two CDC ACM ports.
 *   interface 0/1: log + console (kept first: `make dfu` / `make settime` use if00)
 *   interface 2/3: Kenwood TS-480 CAT, as stock's first port (findings §13)
 *
 * VID:PID 1209:0001 is the pid.codes *test* ID (fine for private bench use; get
 * a registered PID before any release). Deliberately not stock's ffff:0737, so
 * the host never mistakes this build for the stock firmware.
 * Interface protocol 0 (not AT/V.25ter like stock), so ModemManager leaves the
 * port alone and does not eat the boot log. */
#include "tusb.h"
#include "stm32h7xx.h"
#include <string.h>

enum { ITF_CDC = 0, ITF_CDC_DATA, ITF_CAT, ITF_CAT_DATA, ITF_COUNT };
#define EP_CDC_NOTIF 0x81
#define EP_CDC_OUT   0x02
#define EP_CDC_IN    0x82
#define EP_CAT_NOTIF 0x83
#define EP_CAT_OUT   0x04
#define EP_CAT_IN    0x84
#define CONFIG_LEN   (TUD_CONFIG_DESC_LEN + 2 * TUD_CDC_DESC_LEN)

static const tusb_desc_device_t s_dev = {
    .bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE, .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC, .bDeviceSubClass = MISC_SUBCLASS_COMMON, .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x1209, .idProduct = 0x0001, .bcdDevice = 0x0001,
    .iManufacturer = 1, .iProduct = 2, .iSerialNumber = 3, .bNumConfigurations = 1,
};

static const uint8_t s_cfg[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_COUNT, 0, CONFIG_LEN, 0x00, 100),
    TUD_CDC_DESCRIPTOR(ITF_CDC, 4, EP_CDC_NOTIF, 8, EP_CDC_OUT, EP_CDC_IN, 64),
    TUD_CDC_DESCRIPTOR(ITF_CAT, 5, EP_CAT_NOTIF, 8, EP_CAT_OUT, EP_CAT_IN, 64),
};

const uint8_t *tud_descriptor_device_cb(void) { return (const uint8_t *)&s_dev; }
/* test boot (hal/usb_audio.c): the same two ports plus the UAC1 function */
extern bool g_usb_audio;
extern const uint8_t usb_audio_desc[];
extern const uint16_t usb_audio_desc_len;
const uint8_t *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    if (!g_usb_audio) return s_cfg;
    static uint8_t cfg[CONFIG_LEN + 256];
    uint16_t total = (uint16_t)(CONFIG_LEN + usb_audio_desc_len);
    if (total > sizeof cfg) return s_cfg;
    memcpy(cfg, s_cfg, CONFIG_LEN);
    memcpy(cfg + CONFIG_LEN, usb_audio_desc, usb_audio_desc_len);
    cfg[2] = (uint8_t)total; cfg[3] = (uint8_t)(total >> 8);
    cfg[4] = ITF_COUNT + 3;                       /* bNumInterfaces: AC + 2 AS */
    return cfg;
}

static const char *const s_str[] = {
    NULL,                                   /* 0: language, handled below */
    /* Linux names the ports /dev/serial/by-id/usb-<manufacturer>_<product>_<serial>-ifNN,
     * so these two give usb-Galena_SDR_<serial>-if00 (the Makefile looks for Galena_SDR) */
    "Galena",                               /* 1: manufacturer */
    "SDR",                                  /* 2: product */
    NULL,                                   /* 3: serial = chip unique ID */
    "Galena SDR log and console",            /* 4: CDC interface */
    "Galena SDR CAT (TS-480)",               /* 5: CAT interface */
    "Galena SDR receiver audio",             /* 6: audio control */
    "Galena SDR audio 16 kHz",               /* 7: demodulated audio */
    "Galena SDR I/Q 160 kHz",                /* 8: raw I/Q */
};

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    static uint16_t d[1 + 32];
    size_t n;
    if (index == 0) {
        d[1] = 0x0409; n = 1;
    } else if (index == 3) {
        static const char hex[] = "0123456789ABCDEF";
        const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE;
        n = 0;
        for (int w = 0; w < 3; ++w)
            for (int s = 28; s >= 0; s -= 4) d[1 + n++] = (uint16_t)hex[(uid[w] >> s) & 0xfu];
    } else if (index < sizeof s_str / sizeof s_str[0]) {
        const char *s = s_str[index];
        n = strlen(s); if (n > 32) n = 32;
        for (size_t i = 0; i < n; ++i) d[1 + i] = (uint16_t)s[i];
    } else {
        return NULL;
    }
    d[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return d;
}

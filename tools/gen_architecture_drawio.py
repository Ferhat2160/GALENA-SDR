#!/usr/bin/env python3
"""Generate docs/architecture.drawio: UML component/package view of the firmware.

Usage: python3 tools/gen_architecture_drawio.py [output]   (default: docs/architecture.drawio)
The layout is hand-placed; update it when modules are added or moved.
"""
import os
import sys
from xml.sax.saxutils import escape

cells = []
PKGS = set()
OFF = 22
_id = [1]


def nid():
    _id[0] += 1
    return f"c{_id[0]}"


def esc(s):
    return escape(s, {'"': "&quot;"})


PKG = ("shape=folder;fontStyle=1;spacingTop=10;tabWidth=110;tabHeight=22;tabPosition=left;"
       "html=1;whiteSpace=wrap;align=left;verticalAlign=top;spacingLeft=10;fontSize=14;"
       "container=1;collapsible=0;recursiveResize=0;")


def package(name, x, y, w, h, fill, stroke, note=""):
    i = nid()
    label = f"<b>{name}</b>" + (f"<br><font style='font-size:11px;font-weight:normal' color='#555555'>{note}</font>" if note else "")
    cells.append(("v", i, "1", label, PKG + f"fillColor={fill};strokeColor={stroke};", x, y, w, h + OFF))
    PKGS.add(i)
    return i


def group(parent, name, x, y, w, h, stroke):
    if parent in PKGS: y += OFF
    i = nid()
    st = (f"rounded=1;arcSize=4;dashed=1;fillColor=none;strokeColor={stroke};html=1;whiteSpace=wrap;"
          "align=left;verticalAlign=top;spacingLeft=8;fontSize=11;fontStyle=2;fontColor=#333333;"
          "container=1;collapsible=0;")
    cells.append(("v", i, parent, name, st, x, y, w, h))
    return i


def comp(parent, name, desc, x, y, w=180, h=80, fill="#ffffff", stroke="#666666", stereo="module"):
    if parent in PKGS: y += OFF
    i = nid()
    label = (f"<font style='font-size:10px' color='#666666'>«{stereo}»</font><br><b>{name}</b>"
             f"<hr style='margin:2px 0'><font style='font-size:10px'>{desc}</font>")
    st = (f"rounded=0;html=1;whiteSpace=wrap;verticalAlign=top;spacingTop=-2;fontSize=12;"
          f"fillColor={fill};strokeColor={stroke};")
    cells.append(("v", i, parent, label, st, x, y, w, h))
    return i


def node(parent, name, desc, x, y, w=140, h=70):
    if parent in PKGS: y += OFF
    i = nid()
    label = (f"<font style='font-size:10px' color='#666666'>«device»</font><br><b>{name}</b>"
             f"<br><font style='font-size:10px'>{desc}</font>")
    st = ("shape=cube;whiteSpace=wrap;html=1;boundedLbl=1;backgroundOutline=1;darkOpacity=0.05;"
          "darkOpacity2=0.1;size=10;fillColor=#f5f5f5;strokeColor=#666666;fontSize=12;verticalAlign=top;")
    cells.append(("v", i, parent, label, st, x, y, w, h))
    return i


def note(text, x, y, w, h):
    i = nid()
    st = ("shape=note;size=14;whiteSpace=wrap;html=1;align=left;verticalAlign=top;spacingLeft=6;"
          "fillColor=#fff2cc;strokeColor=#d6b656;fontSize=11;")
    cells.append(("v", i, "1", text, st, x, y, w, h))
    return i


EDGE_BASE = "edgeStyle=orthogonalEdgeStyle;rounded=1;html=1;fontSize=10;labelBackgroundColor=#ffffff;jettySize=auto;"
USE = EDGE_BASE + "dashed=1;endArrow=open;endFill=0;strokeColor=#555555;"
REAL = EDGE_BASE + "dashed=1;endArrow=block;endFill=0;endSize=10;strokeColor=#7a5c00;"
COMPOSE = EDGE_BASE + "endArrow=none;startArrow=diamondThin;startFill=1;startSize=14;strokeColor=#333333;"
FLOW = EDGE_BASE + "endArrow=block;endFill=1;strokeColor=#1f6fd1;strokeWidth=2.5;fontColor=#1f6fd1;fontStyle=1;"
CTRL = EDGE_BASE + "endArrow=open;endFill=0;strokeColor=#b85450;strokeWidth=1.5;fontColor=#b85450;"


def edge(src, dst, style, label="", extra="", lx=0):
    i = nid()
    cells.append(("e", i, "1", label, style + extra, src, dst, lx))
    return i


# ------------------------------------------------------------------ title
t = nid()
cells.append(("v", t, "1",
              "<b style='font-size:20px'>Galena SDR / Malahit-DSP open firmware: component view (UML)</b>"
              "<br><font style='font-size:12px'>STM32H743 @ 480 MHz · bare metal (no RTOS) · "
              "packages = source directories · generated from the include graph, Makefile and app/main.c</font>",
              "text;html=1;align=left;verticalAlign=top;whiteSpace=wrap;", 40, 0, 1400, 50))

# ------------------------------------------------------------------ app
app = package("app/", 620, 70, 1140, 220, "#dae8fc", "#6c8ebf",
              "application layer: orchestration, persistence, radio control")
main = comp(app, "main", "SAI ISR callback app_sai_block(); main loop: UI actions, "
            "apply_settings() / retune(), start_decoder(), decoder callbacks on_*(), "
            "console commands, 4 s FRAM autosave, stats", 20, 40, 330, 110, "#ffffff", "#1f4e8c",
            stereo="component")
settings = comp(app, "settings", "settings_t record: defaults, sanitize, CRC; "
                "load/save via set_read_fn / set_write_fn = hal fram_read / fram_write", 380, 40, 200, 90)
band_plan = comp(app, "band_plan", "band_of(), band_nearest(), band_plan_preset(): "
                 "decoder → frequency + mode", 600, 40, 190, 90)
cat = comp(app, "cat", "Kenwood TS-480 CAT emulation: cat_feed()", 810, 40, 150, 90)
usb_desc = comp(app, "usb_desc", "TinyUSB descriptors (CDC ×2 + UAC1), tusb_config.h", 980, 40, 140, 90)

# ------------------------------------------------------------------ ui
ui_p = package("ui/", 40, 330, 540, 420, "#e1d5e7", "#9673a6", "display, touch/knob UI, console")
ui = comp(ui_p, "ui", "stock-style screens & menus; ui_touch(), ui_encoders() → ui_action_t; "
          "ui_draw(), decode lines, SSTV view", 20, 40, 240, 100, stroke="#9673a6", stereo="component")
spectrum = comp(ui_p, "spectrum", "spec_t: spectrum trace + waterfall; spec_push(), spec_draw()", 290, 40, 220, 100)
gfx = comp(ui_p, "gfx", "row-based renderer: fill, text, rect over ILI9488 (DMA)", 290, 170, 220, 90)
fonts = comp(ui_p, "fonts_gen", "generated bitmap fonts (tools/gen_fonts.py)", 290, 290, 220, 80)
console = comp(ui_p, "console", "log ring (cring) + line editor (cline_feed → cmd_t)", 20, 170, 240, 90)
bench = comp(ui_p, "screen_bench", "bench / diagnostics screen", 20, 290, 240, 80)

# ------------------------------------------------------------------ dsp
dsp_p = package("dsp/", 620, 330, 700, 560, "#d5e8d4", "#82b366",
                "portable DSP (also built for host tests)")
nb = comp(dsp_p, "noise_blanker", "nb_process_iq16(): impulse blanking on int16 I/Q, in place",
          20, 50, 200, 90, stroke="#82b366")
rx = comp(dsp_p, "rx_chain", "rx_t: shift, decimate 160→16 kHz, filters; demod AM/SAM/SSB/CW/NFM/WFM(+stereo), notch",
          250, 50, 210, 100, stroke="#2d7a2d", stereo="component")
rds = comp(dsp_p, "rds", "RDS: PS / RT / PI from the WFM MPX", 490, 50, 190, 90)
ap = comp(dsp_p, "audio_proc (+ ap_nr)", "AGC, spectral NR, EQ presets, (adaptive) squelch",
          250, 190, 210, 90, stroke="#82b366")
aout = comp(dsp_p, "audio_out", "resample 16 → 160 kHz, volume, L/R render into SAI TX buffer",
            490, 190, 190, 90)
spec_fft = comp(dsp_p, "spec_fft", "IQ snapshot → spectrum columns (dB), zoom", 20, 190, 200, 90)
siq = comp(dsp_p, "sonde_iq", "ISR tap: shift + decimate to 32 kHz complex I/Q ring (×2 instances)",
           20, 330, 200, 90)
wiq = comp(dsp_p, "wide_iq", "ISR tap: full-rate 160 kHz complex I/Q ring", 250, 330, 210, 90)
filt = comp(dsp_p, "filters_gen.h", "generated FIR/IIR coefficients (tools/design_filters.py)",
            490, 330, 190, 90, fill="#f5f5f5", stereo="header")
note_dsp = cells.append(("v", nid(), dsp_p,
                         "<i>Signal-path stages run in the SAI DMA ISR; consumers read the rings in the main loop.</i>",
                         "text;html=1;whiteSpace=wrap;fontSize=11;align=left;", 20, 472, 660, 40))

# ------------------------------------------------------------------ decoders
dec_p = package("decoders/", 1360, 330, 1000, 880, "#ffe6cc", "#d79b00",
                "digital-mode decoders; main.start_decoder() runs one at a time (heap-allocated)")
g_audio = group(dec_p, "fed by 16 kHz demodulated audio (decoder ring in main)", 20, 45, 960, 460, "#d79b00")
W, H = 170, 70
ftx_rx = comp(g_audio, "ftx_rx", "FT8 / FT4 slot buffer, a-priori, subtraction", 15, 30, W, H, stroke="#d79b00", stereo="component")
ftx_dec = comp(g_audio, "ftx_dec", "candidate decode, LDPC, CRC", 205, 30, W, H)
ftx_bb = comp(g_audio, "ftx_bb", "baseband / signal subtraction", 395, 30, W, H)
wspr_rx = comp(g_audio, "wspr_rx", "WSPR-2 2-min slot capture", 585, 30, W, H, stroke="#d79b00", stereo="component")
wspr_dec = comp(g_audio, "wspr_dec", "port of wsprd: sync, symbols", 775, 30, W, H)
wspr_fano = comp(g_audio, "wspr_fano", "Fano sequential decoder", 585, 150, W, H)
wspr_msg = comp(g_audio, "wspr_msg", "message unpack, hashed calls", 775, 150, W, H)
cw = comp(g_audio, "cw_rx", "Morse, auto speed / pitch", 15, 150, W, H, stroke="#d79b00", stereo="component")
rtty = comp(g_audio, "rtty_rx", "Baudot 45.45–75 Bd, any shift", 205, 150, W, H, stroke="#d79b00", stereo="component")
aprs = comp(g_audio, "aprs_rx + aprs_parse", "AFSK 1200 / AX.25; positions, Mic-E", 395, 150, W, H, stroke="#d79b00", stereo="component")
horus = comp(g_audio, "horus_rx", "Horus Binary v1/v2 + UKHAS RTTY", 15, 290, W, H, stroke="#d79b00", stereo="component")
horus_fsk = comp(g_audio, "horus_fsk", "4FSK demod (horusdemodlib port)", 205, 290, W, H)
horus_l2 = comp(g_audio, "horus_l2", "Golay FEC, de-interleave, CRC", 395, 290, W, H)
sstv = comp(g_audio, "sstv_rx", "Robot, Martin, Scottie, PD; VIS", 585, 290, W, H, stroke="#d79b00", stereo="component")
navtex = comp(g_audio, "navtex_rx", "NAVTEX / SITOR-B FEC, 100 Bd FSK, AFC", 15, 380, W, H, stroke="#d79b00", stereo="component")
wefax = comp(g_audio, "wefax_rx", "HF fax 120/576: tones, phasing, lines", 205, 380, W, H, stroke="#d79b00", stereo="component")

g_iq32 = group(dec_p, "fed by 32 kHz complex I/Q (sonde_iq)", 20, 525, 570, 120, "#d79b00")
rs41 = comp(g_iq32, "rs41_rx", "Vaisala RS41 radiosonde", 15, 32, W, H, stroke="#d79b00", stereo="component")
pocsag = comp(g_iq32, "pocsag_rx", "512/1200/2400 Bd pagers", 200, 32, W, H, stroke="#d79b00", stereo="component")
ais = comp(g_iq32, "ais_rx", "AIS ch A + B (two taps)", 385, 32, W, H, stroke="#d79b00", stereo="component")

g_iq160 = group(dec_p, "fed by 160 kHz I/Q (wide_iq)", 610, 525, 370, 120, "#d79b00")
mesh = comp(g_iq160, "mesh_rx", "Meshtastic: decrypt, packet decode", 15, 32, W, H, stroke="#d79b00", stereo="component")
lora = comp(g_iq160, "lora_rx", "LoRa CSS demod (SF/BW)", 190, 32, W, H)

g_sup = group(dec_p, "shared support", 20, 665, 960, 120, "#d79b00")
ts = comp(g_sup, "ft8_timesync", "DT-based clock correction (TS_LOCKED)", 15, 32, 200, H)
utc = comp(g_sup, "utc_clock", "software UTC, 1 kHz tick, slew; seeded from hal/rtc", 245, 32, 200, H)
geo = comp(g_sup, "geo", "Maidenhead locator, distance & bearing", 475, 32, 200, H)
cells.append(("v", nid(), dec_p,
              "<i>Each decoder: *_create()/*_init() with a cfg + callback; main pushes samples and receives decodes via on_*() callbacks → ui_decode_line() + USB log.</i>",
              "text;html=1;whiteSpace=wrap;fontSize=11;align=left;", 20, 822, 960, 40))

# ------------------------------------------------------------------ drivers
drv_p = package("drivers/", 40, 790, 540, 330, "#f8cecc", "#b85450",
                "portable chip drivers; declare a 'board transport' the HAL implements")
msi = comp(drv_p, "msi001", "Mirics tuner: PLL, gains (24-bit serial)", 20, 50, 160, 90)
codec = comp(drv_p, "codec_nau88c22", "codec as I/Q digitiser: register set-up", 190, 50, 160, 90)
fe = comp(drv_p, "frontend", "band-pass filters, LF preselector, preamp, attenuator", 360, 50, 160, 90)
ili = comp(drv_p, "ili9488", "480×320 LCD controller", 20, 180, 160, 90)
ft6 = comp(drv_p, "ft6x36", "capacitive touch controller", 190, 180, 160, 90)
enc = comp(drv_p, "encoder", "quadrature knob decoding", 360, 180, 160, 90)

# ------------------------------------------------------------------ hal
hal_p = package("hal/", 40, 1170, 1280, 300, "#fff2cc", "#d6b656",
                "STM32H743 hardware abstraction (hal.h) on CMSIS core + cmsis_device_h7")
HW, HH = 165, 80
hx = lambda k: 20 + k * 178
board = comp(hal_p, "board", "GPIO, delays, speaker; board transport for msi001/codec/frontend", hx(0), 45, HW, HH + 10)
clock = comp(hal_p, "clock", "PLL 480 MHz, MPU / cache", hx(1), 45, HW, HH + 10)
sai = comp(hal_p, "sai_dma", "SAI A/B + DMA ping-pong → app_sai_block()", hx(2), 45, HW, HH + 10, stroke="#1f6fd1")
lcd = comp(hal_p, "lcd_bus", "LCD bus + backlight PWM", hx(3), 45, HW, HH + 10)
touch = comp(hal_p, "touch_i2c", "I²C for FT6x36", hx(4), 45, HW, HH + 10)
inp = comp(hal_p, "input", "encoders, knob-button ADC, power button", hx(5), 45, HW, HH + 10)
fram = comp(hal_p, "fram", "SPI FRAM read / write", hx(6), 45, HW, HH + 10)
rtc = comp(hal_p, "rtc", "LSE RTC, UTC in ms", hx(0), 170, HW, HH)
fault = comp(hal_p, "fault", "fault capture, watchdog, reset cause", hx(1), 170, HW, HH)
dfu = comp(hal_p, "dfu_boot", "jump to ROM DFU bootloader", hx(2), 170, HW, HH)
rtt = comp(hal_p, "rtt", "rtt_printf() log (RTT + USB)", hx(3), 170, HW, HH)
usb_cdc = comp(hal_p, "usb_cdc", "TinyUSB task (low-prio SWI); CDC0 → ui/console, CDC1 → app/cat", hx(4), 170, HW, HH)
usb_audio = comp(hal_p, "usb_audio", "UAC1: 16 kHz audio + 160 kHz I/Q", hx(5), 170, HW, HH)
sysc = comp(hal_p, "syscalls", "newlib stubs, heap (_sbrk)", hx(6), 170, HW, HH)

# ------------------------------------------------------------------ hardware
hw_p = package("hardware (Malahit-DSP1)", 40, 1520, 1280, 150, "#f5f5f5", "#666666", "")
nx = lambda k: 15 + k * 140
hw_mcu = node(hw_p, "STM32H743", "Cortex-M7", nx(0), 50, 125, 80)
hw_tuner = node(hw_p, "MSI001", "tuner IC", nx(1), 50, 125, 80)
hw_codec = node(hw_p, "NAU88C22", "codec (I/Q in, audio out)", nx(2), 50, 125, 80)
hw_fe = node(hw_p, "RF front end", "BPF / preamp / att", nx(3), 50, 125, 80)
hw_lcd = node(hw_p, "ILI9488 LCD", "+ FT6x36 touch", nx(4), 50, 125, 80)
hw_knobs = node(hw_p, "Encoders", "2 knobs + buttons", nx(5), 50, 125, 80)
hw_fram = node(hw_p, "FRAM", "settings + memories", nx(6), 50, 125, 80)
hw_xtal = node(hw_p, "32 kHz LSE", "RTC + backup battery", nx(7), 50, 125, 80)
hw_pc = node(hw_p, "USB host (PC)", "console, CAT, UAC1, DFU", nx(8), 50, 125, 80)

# ------------------------------------------------------------------ third_party
tp_p = package("third_party/", 1360, 1250, 760, 170, "#eeeeee", "#888888",
               "pinned vendored code (third_party/VERSIONS.txt)")
ft8lib = comp(tp_p, "ft8_lib", "ft8/ (decode, LDPC, CRC, message) + fft/kiss_fft", 20, 50, 220, 90, fill="#f9f9f9", stereo="library")
tusb = comp(tp_p, "TinyUSB", "device stack: usbd, CDC, dwc2 driver", 260, 50, 220, 90, fill="#f9f9f9", stereo="library")
cmsis = comp(tp_p, "CMSIS core + cmsis_device_h7", "registers, startup, system_stm32h7xx", 500, 50, 220, 90, fill="#f9f9f9", stereo="library")

# ------------------------------------------------------------------ host / tools
ht_p = package("host/ + tools/", 1360, 1460, 1000, 270, "#f0f0f0", "#999999", "off-target verification and generators")
tests = comp(ht_p, "host/test_*.c", "make test: links app/, drivers/ (fake board transport, stock golden vectors), dsp/, decoders/, ui/", 20, 50, 300, 100, stereo="test suite")
m7 = comp(ht_p, "host/*_m7/ benches", "decoder cycle counts on the M7 (m7bench)", 340, 50, 200, 100, stereo="test suite")
smoke = comp(ht_p, "tools/fw_smoke.py", "make smoke: boot firmware in Unicorn, compare HW set-up with stock", 560, 50, 200, 100, stereo="tool")
gens = comp(ht_p, "tools/design_filters.py, gen_fonts.py", "generate filters_gen.h, fonts_gen.c", 780, 50, 200, 100, stereo="tool")

# ------------------------------------------------------------------ legend + notes
leg = note("<b>Legend</b><br>"
           "<font color='#1f6fd1'><b>━━▶</b></font> signal / data flow (ISR path in bold blue)<br>"
           "<font color='#555555'>- - -▷</font> dependency «use» (#include / call)<br>"
           "<font color='#7a5c00'>- - -▷ (hollow triangle)</font> «realize»: HAL implements a driver's board transport<br>"
           "◆── composition (owns / is built from)<br>"
           "<font color='#b85450'>──▷</font> control (configure / tune / start)<br>"
           "«component» = top-level unit with own state; «module» = C file pair",
           40, 60, 540, 140)
thr = note("<b>Execution contexts</b><br>"
           "• SAI DMA half/full IRQ → <b>app_sai_block()</b>: NB → rx_chain → audio_proc → audio_out; taps; spectrum snapshot<br>"
           "• 1 kHz tick: app_tick_1khz(), utc_tick_1khz()<br>"
           "• Lowest-priority SWI: TinyUSB tud_task() (usb_cdc, usb_audio)<br>"
           "• Main loop: UI, apply_settings(), decoders, console, autosave",
           1780, 70, 580, 130)

# ------------------------------------------------------------------ edges: signal path
edge(hw_codec, sai, FLOW, "I/Q int16 @ 160 kHz")
edge(sai, nb, FLOW, "app_sai_block(iq)", "exitX=0.5;exitY=0;entryX=0.5;entryY=1;")
edge(nb, rx, FLOW, "I/Q")
edge(rx, ap, FLOW, "audio 16 kHz")
edge(ap, aout, FLOW, "")
edge(aout, sai, FLOW, "audio out (TX half)", "exitX=0.5;exitY=1;entryX=0.75;entryY=0;")
edge(sai, hw_codec, FLOW, "", "exitX=0.25;exitY=1;entryX=0.75;entryY=0;")
edge(nb, siq, FLOW, "I/Q tap", "exitX=0;exitY=0.75;entryX=0;entryY=0.5;")
edge(nb, wiq, FLOW, "I/Q tap", "exitX=0.25;exitY=1;entryX=0;entryY=0.25;")
edge(rx, g_audio, FLOW, "decoder audio ring (16 kHz float)", "exitX=0.75;exitY=0;entryX=0;entryY=0.1;")
edge(siq, g_iq32, FLOW, "32 kHz I/Q ring", "exitX=0.5;exitY=1;entryX=0;entryY=0.5;")
edge(wiq, g_iq160, FLOW, "160 kHz I/Q ring", "exitX=0.5;exitY=1;entryX=0.5;entryY=1;")
edge(spec_fft, spectrum, FLOW, "columns dB (spec_push)", "", -0.4)
edge(ap, usb_audio, FLOW, "audio + I/Q", "exitX=0.25;exitY=1;entryX=0.5;entryY=0;")

# ------------------------------------------------------------------ edges: composition
edge(rx, rds, COMPOSE)
edge(ftx_rx, ftx_dec, COMPOSE)
edge(ftx_rx, ftx_bb, COMPOSE, "", "exitX=0.5;exitY=0;entryX=0.5;entryY=0;")
edge(wspr_rx, wspr_dec, COMPOSE)
edge(wspr_dec, wspr_fano, COMPOSE, "", "exitX=0.25;exitY=1;entryX=0.75;entryY=0;")
edge(wspr_dec, wspr_msg, COMPOSE, "", "exitX=0.5;exitY=1;entryX=0.5;entryY=0;")
edge(horus, horus_fsk, COMPOSE)
edge(horus, horus_l2, COMPOSE, "", "exitX=0.5;exitY=1;entryX=0.5;entryY=1;")
edge(mesh, lora, COMPOSE)

# ------------------------------------------------------------------ edges: control from main
edge(main, ui_p, CTRL, "ui_touch / ui_draw / decode lines", "exitX=0;exitY=0.5;entryX=0.5;entryY=0;", 0.3)
edge(main, dsp_p, CTRL, "rx_set_mode, audio_proc_config, taps", "exitX=0.5;exitY=1;entryX=0.3;entryY=0;")
edge(main, dec_p, CTRL, "start_decoder() / push / on_*()", "exitX=1;exitY=0.75;entryX=0.2;entryY=0;")
edge(main, drv_p, CTRL, "retune(): msi001, frontend, codec", "exitX=0;exitY=0.85;entryX=1;entryY=0.1;", 0.75)
edge(main, settings, USE)
edge(main, band_plan, USE, "", "exitX=0.75;exitY=0;entryX=0.5;entryY=0;")
edge(band_plan, settings, USE)

# ------------------------------------------------------------------ edges: dependencies
edge(ui, settings, USE, "edits settings_t", "exitX=0.75;exitY=0;entryX=0.25;entryY=1;")
edge(ui, spectrum, USE)
edge(ui, gfx, USE, "", "exitX=1;exitY=0.85;entryX=0;entryY=0.3;")
edge(spectrum, gfx, USE)
edge(fonts, gfx, USE)
edge(bench, gfx, USE, "", "exitX=1;exitY=0.3;entryX=0;entryY=0.8;")
edge(gfx, ili, USE, "", "exitX=0.5;exitY=1;entryX=0.75;entryY=0;")
edge(spec_fft, rx, USE)
edge(rx, filt, USE, "", "exitX=1;exitY=0.85;entryX=0.5;entryY=0;")
edge(aout, filt, USE)
edge(ts, utc, USE)
edge(usb_cdc, tusb, USE, "", "exitX=1;exitY=0.5;entryX=0;entryY=0.5;")
edge(inp, enc, USE, "", "exitX=0.5;exitY=0;entryX=1;entryY=0.5;")

# realize: HAL implements the driver transports
edge(board, msi, REAL, "board transport", "exitX=0.25;exitY=0;entryX=0.5;entryY=1;")
edge(board, codec, REAL, "", "exitX=0.5;exitY=0;entryX=0.5;entryY=1;")
edge(board, fe, REAL, "", "exitX=0.75;exitY=0;entryX=0.25;entryY=1;")
edge(lcd, ili, REAL, "", "exitX=0.5;exitY=0;entryX=0.5;entryY=1;")
edge(touch, ft6, REAL, "", "exitX=0.25;exitY=0;entryX=0.75;entryY=1;")

edge(dec_p, ft8lib, USE, "ftx_*: ft8/ decode, LDPC, CRC; kiss_fft", "exitX=0.1;exitY=1;entryX=0.5;entryY=0;", -0.7)
edge(dsp_p, ft8lib, USE, "kiss_fft (spec_fft, ap_nr)", "exitX=1;exitY=0.97;entryX=0;entryY=0.5;", 0.3)
edge(usb_cdc, tusb, USE, "", "exitX=1;exitY=0.25;entryX=0.5;entryY=1;")
edge(usb_cdc, hw_pc, EDGE_BASE + "endArrow=block;startArrow=block;endFill=1;startFill=1;strokeColor=#1f6fd1;strokeWidth=1.5;fontColor=#1f6fd1;",
     "CDC console / CAT", "exitX=0.5;exitY=1;entryX=0.15;entryY=0;", -0.3)
edge(usb_audio, hw_pc, FLOW, "UAC1", "exitX=0.5;exitY=1;entryX=0.6;entryY=0;", -0.3)

# drivers / hal to hardware
edge(hal_p, hw_p, USE, "GPIO · SPI · I²C · SAI · USB OTG FS", "exitX=0.5;exitY=1;entryX=0.5;entryY=0;")

# ------------------------------------------------------------------ write
out = ['<mxfile host="app.diagrams.net" type="device">',
       '  <diagram id="arch" name="Component view">',
       '    <mxGraphModel dx="2400" dy="1700" grid="1" gridSize="10" guides="1" tooltips="1" connect="1" '
       'arrows="1" fold="1" page="1" pageScale="1" pageWidth="2420" pageHeight="1780" math="0" shadow="0">',
       '      <root>', '        <mxCell id="0" />', '        <mxCell id="1" parent="0" />']
for c in cells:
    if c[0] == "v":
        _, i, p, label, st, x, y, w, h = c
        out.append(f'        <mxCell id="{i}" value="{esc(label)}" style="{esc(st)}" vertex="1" parent="{p}">'
                   f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry" /></mxCell>')
    else:
        _, i, p, label, st, s, d, lx = c
        out.append(f'        <mxCell id="{i}" value="{esc(label)}" style="{esc(st)}" edge="1" parent="{p}" '
                   f'source="{s}" target="{d}"><mxGeometry x="{lx}" relative="1" as="geometry" /></mxCell>')
out += ['      </root>', '    </mxGraphModel>', '  </diagram>', '</mxfile>', '']
dst = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "..", "docs", "architecture.drawio")
with open(dst, "w") as f:
    f.write("\n".join(out))
print(f"{len(cells)} cells")

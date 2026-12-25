# NOTICE

GALENA SDR is an open firmware for the Malahit DSP1 receiver (STM32H743).

It is a fork of **Cooee.SDR** by **VK3TR** (open-source firmware for the Malahit DSP1),
released under the **GNU General Public License v3** (see `LICENSE`). The author notices
of the original project are kept in the source files. The last commit of the original
project in this history is tagged `upstream-base`.

Changes and additions in GALENA SDR (by Selenium2106, written with Claude):
noise reduction models, automatic notch, noise blanker interpolation, noise presets,
scanner, listening log, satellites with Doppler, world map, low-battery warning,
manual audio gain, CPU speed steps, IF offset, drag-to-tune, touch filter,
reorganised menus (HARD / AUDIO / NOISE / VISUAL / MODE / TOOLS), local-time clock,
redesigned main screen (thin S-meter, span in kHz), frequency colour by HF propagation,
propagation overlay and solar flux setting, easy mode, setup wizard, FFT min/max,
EMI reduction, power hold / deep sleep, encoder error filter, Meteor LRPT decoder.

Third-party components keep their own licences:

- `third_party/ft8_lib` (MIT) and its `kiss_fft` (BSD-3-Clause)
- `third_party/tinyusb` (MIT), CMSIS_5 (Apache-2.0) and `cmsis_device_h7` (ST, Apache-2.0)

Code ported from other GPL projects (these keep their copyright and licence):

- WSPR decoder (`decoders/wspr_*.c`): ported from `wsprd`, WSJT-X (GPLv3; K1JT, K9AN, KA9Q).
- Horus decoder (`decoders/horus_*`): ported from `horusdemodlib` (LGPL-2.1, used under its GPL option).
- Meteor LRPT decoder (`decoders/lrpt_*`): the Reed-Solomon, packet and image decoding follow `meteor_decoder` / medet by Artem Litvinov (artlav, GPL-3.0); the demodulator design (OQPSK, Costas loop) follows ideas from `meteor_demod` (dbdexter, GPL-3.0). Written for this firmware and checked only against a synthetic signal and on the radio's bench.
- Neural noise reduction (NR Model NEURAL, `dsp/ap_cnr*`, `dsp/ap_hamnoise*`, `tools/nr_train`, `host/test_cnr.c`): taken from **Cooee.SDR** by VK3TR (GPLv3), who wrote the Cooee NR voice network and its training code. The network was trained on LibriSpeech (CC BY 4.0, V. Panayotov et al.) and noise recorded on the radio, with HamNoise v3 as a teacher. The CW model and the STFT code are **HamNoise v2** by e04 (MIT, `third_party/hamnoise`).

See `third_party/VERSIONS.txt` for the exact versions.

The Malahit DSP is a product of the Malahiteam (RX9CIM, R6DAN, R6DCY). This project is
not affiliated with them.

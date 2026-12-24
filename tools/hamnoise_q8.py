#!/usr/bin/env python3
"""HamNoise v2 models: int8 weights for the firmware.

Reads the float model headers vendored from https://github.com/e04/HamNoise (MIT,
(c) 2026 e04) at 4efe0c5 (third_party/hamnoise/generated/{cw,voice}_model_weights.h)
and writes dsp/ap_hamnoise_q8.h, used by dsp/ap_hamnoise_net.c.

  hamnoise_q8.py            write dsp/ap_hamnoise_q8.h

The matrices (band encoder, GRU input and hidden, fc1, fc2) become int8 with one
float scale per output row, w = q * scale (symmetric); norms and biases stay float.
385 KB of float weights become 103 KB, which keeps the image (and the NN=1 image) under
the 1 MB the radio's ROM DFU loader can write. host/test_audio_proc.c checks the int8
gains against the float model.
"""
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
SRC = os.path.join(ROOT, 'third_party', 'hamnoise', 'generated')
OUT = os.path.join(ROOT, 'dsp', 'ap_hamnoise_q8.h')

ARR = re.compile(r'static const (float|int) (?:DENOISE_MODEL_ATTR )?(\w+)\[(\d+)\] = \{([^}]*)\};', re.S)
FLD = re.compile(r'\.(\w+) = ([^,\n]+),')


def parse(path):
    text = open(path).read()
    arrays = {}
    for typ, name, n, body in ARR.findall(text):
        vals = [float(v.rstrip('f')) if typ == 'float' else int(v) for v in re.findall(r'[-+0-9.eE]+f?', body)]
        assert len(vals) == int(n), (name, len(vals), n)
        arrays[name] = vals
    model = text[text.index('_model = {'):]
    fields = dict(FLD.findall(model))
    return arrays, fields


def q8_rows(w, rows, cols):
    """per-row symmetric int8: returns (scales[rows], q[rows*cols])"""
    sc, q = [], []
    for r in range(rows):
        row = w[r * cols:(r + 1) * cols]
        m = max(abs(v) for v in row) or 1.0
        s = m / 127.0
        sc.append(s)
        q += [max(-127, min(127, int(round(v / s)))) for v in row]
    return sc, q


def q8_bands(w, widths, embeds):
    sc, q, off = [], [], 0
    for wd, em in zip(widths, embeds):
        s, qq = q8_rows(w[off:off + wd * em], em, wd)
        sc += s; q += qq; off += wd * em
    assert off == len(w)
    return sc, q


def c_arr(typ, name, vals, per=12):
    if typ == 'float':
        items = ['%.9gf' % v for v in vals]
    else:
        items = [str(v) for v in vals]
    lines = [', '.join(items[i:i + per]) for i in range(0, len(items), per)]
    return 'static const %s %s[%d] = {\n    %s\n};\n' % (typ, name, len(vals), ',\n    '.join(lines))


def emit(prefix, cname, arrays, fields):
    out, nbytes = [], 0
    A = lambda f: arrays[fields[f].strip()]
    H = int(fields['hidden_size']); B = int(fields['input_bins'])
    nb = int(fields.get('num_bands', '0'))
    enc = int(fields.get('encoder_size', '0'))
    gin = enc if nb else B

    def put(typ, suffix, vals):
        nonlocal nbytes
        out.append(c_arr(typ, '%s_%s' % (cname, suffix), vals))
        nbytes += len(vals) * (1 if typ == 'int8_t' else (2 if typ == 'int16_t' else 4))

    if nb:
        widths, embeds = A('band_widths'), A('band_embed_dims')
        put('int16_t', 'bw', widths); put('int16_t', 'be', embeds)
        s, q = q8_bands(A('band_encoder_weight'), widths, embeds)
        put('float', 'band_s', s); put('int8_t', 'band_q', q); put('float', 'band_b', A('band_encoder_bias'))
    put('float', 'in_w', A('input_norm_weight')); put('float', 'in_b', A('input_norm_bias'))
    for nm, f, rows, cols in (('ih', 'gru_weight_ih', 3 * H, gin), ('hh', 'gru_weight_hh', 3 * H, H),
                              ('fc1', 'fc1_weight', H, H), ('fc2', 'fc2_weight', B, H)):
        s, q = q8_rows(A(f), rows, cols)
        put('float', nm + '_s', s); put('int8_t', nm + '_q', q)
    put('float', 'ih_b', A('gru_bias_ih')); put('float', 'hh_b', A('gru_bias_hh'))
    put('float', 'out_w', A('output_norm_weight')); put('float', 'out_b', A('output_norm_bias'))
    put('float', 'fc1_b', A('fc1_bias')); put('float', 'fc2_b', A('fc2_bias'))
    m = cname
    band = ('.num_bands = %d, .encoder_size = %d, .band_widths = %s_bw, .band_embeds = %s_be,\n'
            '    .band_s = %s_band_s, .band_q = %s_band_q, .band_b = %s_band_b,\n' % (nb, enc, m, m, m, m, m)) if nb else ''
    out.append('static const ap_hn_q8_model_t %s = {\n'
               '    .max_gain = %sf, .eps = %sf,\n    %s'
               '    .in_w = %s_in_w, .in_b = %s_in_b,\n'
               '    .ih_s = %s_ih_s, .ih_q = %s_ih_q, .ih_b = %s_ih_b, .hh_s = %s_hh_s, .hh_q = %s_hh_q, .hh_b = %s_hh_b,\n'
               '    .out_w = %s_out_w, .out_b = %s_out_b,\n'
               '    .fc1_s = %s_fc1_s, .fc1_q = %s_fc1_q, .fc1_b = %s_fc1_b, .fc2_s = %s_fc2_s, .fc2_q = %s_fc2_q, .fc2_b = %s_fc2_b,\n'
               '};\n' % ((m, fields['max_gain'].rstrip('f'), fields['layer_norm_eps'].rstrip('f'), band) + (m,) * 16))
    return ''.join(out), nbytes


def main():
    parts, total = [], 0
    # the CW model only: voice is the Cooee NR network (dsp/ap_cnr.c) since 2026-12-23, so
    # HamNoise's voice model (50 KB as int8) is no longer generated or linked
    for fn, cname in (('cw_model_weights.h', 'k_hn_cw'),):
        arrays, fields = parse(os.path.join(SRC, fn))
        text, n = emit(cname, cname, arrays, fields)
        parts.append('/* %s */\n%s' % (fn, text))
        total += n
    hdr = ('/* ap_hamnoise_q8.h — HamNoise v2 CW model, int8 weights (per-row scale).\n'
           ' * Generated by tools/hamnoise_q8.py from third_party/hamnoise/generated (MIT, (c) 2026 e04).\n'
           ' * Do not edit by hand. %d bytes of weights. */\n'
           '#ifndef AP_HAMNOISE_Q8_H\n#define AP_HAMNOISE_Q8_H\n\n#include "ap_hamnoise_net.h"\n\n' % total)
    open(OUT, 'w').write(hdr + '\n'.join(parts) + '\n#endif\n')
    print('wrote %s: %d bytes of weights' % (os.path.relpath(OUT, ROOT), total))


if __name__ == '__main__':
    sys.exit(main())

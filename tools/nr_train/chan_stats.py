"""Classify the extracted channels: noise only, speech, or carriers. Writes chan_stats.tsv."""
import sys, glob, os, numpy as np
root = sys.argv[1]
rows = []
for f in sorted(glob.glob(os.path.join(root, '*/ch_*.f32'))):
    x = np.fromfile(f, np.float32)[16000:]                 # skip filter settling
    fr = x[: len(x) // 800 * 800].reshape(-1, 800)
    e = 10 * np.log10((fr ** 2).mean(1) + 1e-20)
    p10, p50, p90 = np.percentile(e, [10, 50, 90])
    # tonality: peak-to-median of the long-term spectrum in 300-2700 Hz
    n = 4096; seg = x[: len(x) // n * n].reshape(-1, n) * np.hanning(n)
    S = (np.abs(np.fft.rfft(seg, axis=1)) ** 2).mean(0)
    b = slice(int(300 / 16000 * n), int(2700 / 16000 * n))
    ton = 10 * np.log10(S[b].max() / np.median(S[b]))
    # burstiness at syllable rate: modulation of the 300-2700 Hz energy at 2-8 Hz
    rows.append((f, p50, p90 - p10, ton))
with open(os.path.join(root, 'chan_stats.tsv'), 'w') as o:
    for f, p50, d, t in rows:
        kind = 'carrier' if t > 15 else 'noise' if d < 4.5 else 'busy'
        o.write(f'{os.path.relpath(f, root)}\t{p50:.1f}\t{d:.1f}\t{t:.1f}\t{kind}\n')

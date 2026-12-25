"""Reference scores: the firmware's audio path (host/nr_file, audio input) on the validation set.
  fw_eval.py VAL.npz NR_FILE WORKDIR MODE LEVEL [HNWET]"""
import sys, os, subprocess, numpy as np
from scipy.signal import resample_poly
from concurrent.futures import ThreadPoolExecutor
SKIP, DELAY = 30 * 96, 559                # AP_HN_DELAY at 16 kHz

def si_sdr(y, s):
    y, s = y[SKIP:-192], s[SKIP:-192]
    a = (y @ s) / (s @ s + 1e-12); e = y - a * s
    return 10 * np.log10(((a * s) ** 2).sum() / ((e ** 2).sum() + 1e-12) + 1e-12)

val, nrf, wd, mode, lvl = sys.argv[1:6]
env = dict(os.environ, NOAGC='1')
if len(sys.argv) > 6: env['HNWET'] = sys.argv[6]
os.makedirs(wd, exist_ok=True)
d = np.load(val); x, s = d['x'], d['s']
def one(i):
    u = resample_poly(x[i], 5, 3); u = u * (0.005 / (np.sqrt(np.mean(u ** 2)) + 1e-12))
    fi, fo = os.path.join(wd, f'{i}.s16'), os.path.join(wd, f'{i}.wav')
    u = np.concatenate([u, np.zeros(2000)])          # flush the path's latency
    np.clip(u * 32767, -32768, 32767).astype(np.int16).tofile(fi)
    subprocess.run([nrf, fi, 'audio', fo, mode, lvl], check=True, capture_output=True, env=env)
    y = np.fromfile(fo, np.int16, offset=44).astype(np.float32)
    d = int(os.environ['NRLAG']) if 'NRLAG' in os.environ else {'off': 64, 'spectral': 320, 'neural': 623}[mode]   # measured lags of the audio path (HamNoise voice); NRLAG overrides
    y = np.concatenate([y[d:], np.zeros(d, np.float32)])
    return resample_poly(y, 3, 5)[: len(x[i])]
with ThreadPoolExecutor(14) as ex: ys = list(ex.map(one, range(len(x))))
keep = [i for i in range(len(x)) if np.abs(s[i, SKIP:]).max() > 0]
v = np.mean([si_sdr(ys[i], s[i]) for i in keep]); v0 = np.mean([si_sdr(x[i], s[i]) for i in keep])
print(f'{mode} {lvl}: SI-SDR {v:.2f} dB (noisy {v0:.2f}, {v - v0:+.2f})')

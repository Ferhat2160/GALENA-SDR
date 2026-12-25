"""Reference scores: HamNoise v3 (voice) on the shared validation set.

  v3_eval.py VAL.npz V3RUN.mjs DENOISE.wasm WORKDIR
Each example goes through the v3 WASM on its own (fresh state, as our model is scored),
via node; prints the mean SI-SDR of v3's output and of the noisy input over speech examples.
"""
import sys, os, subprocess, numpy as np
from concurrent.futures import ThreadPoolExecutor
SKIP = 30 * 96

def si_sdr(y, s):
    y, s = y[SKIP:-192], s[SKIP:-192]
    a = (y @ s) / (s @ s + 1e-12); e = y - a * s
    return 10 * np.log10(((a * s) ** 2).sum() / ((e ** 2).sum() + 1e-12) + 1e-12)

def main():
    val, run, wasm, wd = sys.argv[1:5]
    os.makedirs(wd, exist_ok=True)
    d = np.load(val); x, s = d['x'], d['s']
    def one(i):
        fi, fo = os.path.join(wd, f'{i}.in.f32'), os.path.join(wd, f'{i}.v3.f32')
        (x[i] * (0.05 / (np.sqrt(np.mean(x[i] ** 2)) + 1e-12))).astype(np.float32).tofile(fi)   # v3 at a normal level
        subprocess.run(['node', run, wasm, fi, fo], check=True, capture_output=True)
        return np.fromfile(fo, np.float32)
    with ThreadPoolExecutor(14) as ex: ys = list(ex.map(one, range(len(x))))
    np.save(os.path.join(wd, 'v3_out.npy'), np.stack(ys))
    keep = [i for i in range(len(x)) if np.abs(s[i, SKIP:]).max() > 0]
    v3 = np.mean([si_sdr(ys[i], s[i]) for i in keep]); v0 = np.mean([si_sdr(x[i], s[i]) for i in keep])
    print(f'v3 SI-SDR {v3:.2f} dB (noisy {v0:.2f}, +{v3 - v0:.2f}) over {len(keep)} speech examples')

if __name__ == '__main__':
    main()

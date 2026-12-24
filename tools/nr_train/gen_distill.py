"""A fixed set of training examples labelled by HamNoise v3 (the teacher).

  gen_distill.py OUT_DIR N --speech A.i16 [...] --noise noise.f16 --v3run V3BATCH.mjs --wasm denoise.wasm
Writes OUT_DIR/x.f32, s.f32 (clean target), v3.f32 (v3's output): N segments of 4 s each."""
import argparse, os, sys, subprocess, numpy as np
from concurrent.futures import ThreadPoolExecutor
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim
SEG = int(4.0 * sim.FS)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('n', type=int)
    ap.add_argument('--speech', nargs='+', required=True); ap.add_argument('--noise', required=True)
    ap.add_argument('--v3run', required=True); ap.add_argument('--wasm', required=True); ap.add_argument('--jobs', type=int, default=14)
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    b = sim.Banks(a.speech, a.noise, 'train'); rng = np.random.default_rng(777)
    X = np.lib.format.open_memmap(os.path.join(a.out, 'x.npy'), 'w+', np.float32, (a.n, SEG))
    S = np.lib.format.open_memmap(os.path.join(a.out, 's.npy'), 'w+', np.float32, (a.n, SEG))
    for i in range(a.n):
        X[i], S[i] = sim.example(b, rng, SEG)
    X.flush(); S.flush()
    shard = (a.n + a.jobs - 1) // a.jobs
    def run(j):
        lo, hi = j * shard, min(a.n, (j + 1) * shard)
        fi, fo = os.path.join(a.out, f'sh{j}.in.f32'), os.path.join(a.out, f'sh{j}.v3.f32')
        np.ascontiguousarray(X[lo:hi]).tofile(fi)
        subprocess.run(['node', a.v3run, a.wasm, fi, fo, str(SEG)], check=True)
        os.remove(fi)
        return lo, hi, fo
    V = np.lib.format.open_memmap(os.path.join(a.out, 'v3.npy'), 'w+', np.float32, (a.n, SEG))
    with ThreadPoolExecutor(a.jobs) as ex:
        for lo, hi, fo in ex.map(run, range(a.jobs)):
            V[lo:hi] = np.fromfile(fo, np.float32).reshape(hi - lo, SEG); os.remove(fo)
    V.flush(); print(f'{a.n} examples ({a.n * 4 / 3600:.1f} h) labelled by v3 in {a.out}')

if __name__ == '__main__':
    main()

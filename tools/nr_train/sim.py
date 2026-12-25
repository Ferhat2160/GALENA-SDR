"""Training examples: clean speech through a simulated SSB path, plus real noise recorded
from the radio (prep.py banks). Returns (noisy, target) float32 at 9.6 kHz; the target is
the speech after the channel (the net removes noise, not fading or mistuning)."""
import numpy as np
from scipy.signal import hilbert

FS = 9600


class Banks:
    def __init__(self, speech_paths, noise_path, split='train'):
        self.sp = [np.memmap(p, np.int16, 'r') for p in speech_paths]
        self.nz = np.memmap(noise_path, np.float16, 'r')
        self.idx = [l.split('\t') for l in open(noise_path + '.idx').read().splitlines()]
        self.idx = [(int(a), int(b), k) for a, b, k, _ in self.idx]
        # hold out the last 5 % of each speech bank and of each noise channel for validation
        self.split = split

    def speech(self, rng, n):
        s = self.sp[rng.integers(len(self.sp))]
        L = len(s); cut = int(L * 0.95)
        lo, hi = (0, cut - n) if self.split == 'train' else (cut, L - n)
        o = rng.integers(lo, hi)
        return s[o:o + n].astype(np.float32) / 32768.0

    def noise(self, rng, n):
        a, L, _ = self.idx[rng.integers(len(self.idx))]
        cut = int(L * 0.95)
        lo, hi = (0, cut - n) if self.split == 'train' else (cut, L - n)
        o = a + rng.integers(lo, max(lo + 1, hi))
        return self.nz[o:o + n].astype(np.float32)


def band(x, lo, hi, edge=80.0):
    X = np.fft.rfft(x); f = np.fft.rfftfreq(len(x), 1 / FS)
    g = np.clip((f - lo) / edge + 0.5, 0, 1) * np.clip((hi - f) / edge + 0.5, 0, 1)
    g = np.sin(g * np.pi / 2) ** 2
    return np.fft.irfft(X * g, len(x)).astype(np.float32)


def slow(rng, n, fd):
    """complex Gaussian process low-passed to about fd Hz, unit mean power"""
    m = max(4, int(n / FS * fd * 4) + 4)
    c = rng.normal(size=m) + 1j * rng.normal(size=m)
    t = np.linspace(0, m - 3, n)
    r = np.interp(t, np.arange(m), c.real) + 1j * np.interp(t, np.arange(m), c.imag)
    return r / np.sqrt(np.mean(np.abs(r) ** 2))


def speech_track(rng, b, n):
    """speech with natural pauses: 1-3 pieces separated by silences"""
    out = np.zeros(n, np.float32); p = int(rng.uniform(0, 0.6) * FS)
    while p < n:
        L = int(rng.uniform(0.8, 3.0) * FS)
        seg = b.speech(rng, L)
        out[p:p + L] = seg[:max(0, min(L, n - p))]
        p += L + int(rng.choice([0, rng.uniform(0.1, 1.2)]) * FS)
    return out


def active_power(s):
    fr = s[: len(s) // 480 * 480].reshape(-1, 480)
    e = (fr ** 2).mean(1)
    if e.max() <= 0: return 0.0
    return float(e[e > e.max() * 1e-3].mean())


def example(b, rng, n):
    s = speech_track(rng, b, n) if rng.random() > 0.07 else np.zeros(n, np.float32)
    # transmitter: mic EQ tilt and speech processing
    if rng.random() < 0.5:
        g = rng.uniform(1.5, 6); pk = np.abs(s).max() + 1e-9
        s = np.tanh(g * s / pk) / np.tanh(g) * pk
    s = band(s, rng.uniform(100, 400), rng.uniform(2300, 3100))
    # mistuning
    if rng.random() < 0.7:
        a = hilbert(s); df = rng.normal(0, 60)
        s = np.real(a * np.exp(2j * np.pi * df * np.arange(n) / FS)).astype(np.float32)
    # fading: flat (Rician) and selective (two-path)
    if rng.random() < 0.5:
        K = rng.uniform(0, 4); r = slow(rng, n, rng.uniform(0.05, 1.0))
        env = np.abs((np.sqrt(K) + r) / np.sqrt(K + 1))
        s = s * env.astype(np.float32)
    if rng.random() < 0.3:
        a = hilbert(s); d = int(rng.uniform(0.3e-3, 3e-3) * FS) + 1
        ph = np.exp(1j * np.cumsum(rng.normal(0, 2 * np.pi * rng.uniform(0.05, 1) / FS, n)))
        s = np.real(a + rng.uniform(0.3, 1.0) * np.roll(a, d) * ph).astype(np.float32)
    s = band(s, 100, 2800, 60)                                    # the receiver's filter
    # noise: real recorded channels, sometimes two, plus heterodynes / CW interference
    v = b.noise(rng, n)
    if rng.random() < 0.3: v = v + b.noise(rng, n) * rng.uniform(0.3, 1.0)
    if rng.random() < 0.25:
        t = np.arange(n) / FS
        for _ in range(rng.integers(1, 4)):
            f0 = rng.uniform(200, 2800); dr = rng.normal(0, 10)
            tone = np.sin(2 * np.pi * (f0 * t + 0.5 * dr * t * t / (n / FS)) + rng.uniform(0, 6.3))
            if rng.random() < 0.4:                                # keyed (CW-like)
                key = (slow(rng, n, rng.uniform(2, 8)).real > 0).astype(np.float32)
                tone = band(tone * key, 100, 3000, 200)
            v = v + tone * 10 ** (rng.uniform(-15, 5) / 20) * np.sqrt(2)
    pv = float(np.mean(v ** 2)) + 1e-12
    ps = active_power(s)
    if ps > 0:
        snr = rng.uniform(-5, 25)
        v = v * np.sqrt(ps / pv / 10 ** (snr / 10))
    else:
        v = v * 0.05 / np.sqrt(pv)
    gain = 10 ** (rng.uniform(-30, 10) / 20)
    x = (s + v) * gain
    return x.astype(np.float32), (s * gain).astype(np.float32)

"""Cooee NR model: a small causal band-split RNN (after BSRNN) for SSB voice at 9.6 kHz.

Frames: 288-sample sqrt-Hann windows every 96 samples (10 ms); bins 0..120 (0-4 kHz) are
modelled, the rest take bin 120's gain. Every op has a streaming equivalent: the level
normaliser is a one-pole recursion, the time GRUs are causal, the band GRUs run across
the bands of one frame only.
"""
import math, torch, torch.nn as nn, torch.nn.functional as F

FS, NFFT, HOP = 9600, 288, 96
NBIN = 121
LAYOUTS = {
    'k20': [9] + [3] * 7 + [5] * 6 + [6] * 5 + [31],
    'k13': [9] + [6] * 5 + [8] * 4 + [9] * 2 + [32],
    'k12': [9] + [7] * 4 + [8] * 4 + [11] * 2 + [30],
}
for _w in LAYOUTS.values(): assert sum(_w) == NBIN
WIDTHS = LAYOUTS['k20']
NORM_TAU_FRAMES = 50          # level normaliser time constant (0.5 s)
COMP = 0.5                    # feature magnitude compression


def window(device=None):
    return torch.hann_window(NFFT, periodic=True, device=device).sqrt()


def stft(x):
    """x [B, L] (L a multiple of HOP) -> [B, L/HOP, NFFT/2+1] complex. Frame j covers
    samples j*HOP - (NFFT-HOP) .. j*HOP + HOP - 1 (zeros before 0): the frame the
    firmware has when hop j's samples have arrived."""
    f = F.pad(x, (NFFT - HOP, 0)).unfold(-1, NFFT, HOP)
    return torch.fft.rfft(f * window(x.device), dim=-1)


def istft(X, length):
    """overlap-add; sqrt-Hann both ways at hop N/3 sums to 1.5. Output aligned with the
    input (the firmware's output is the same signal NFFT - HOP samples late)."""
    f = torch.fft.irfft(X, NFFT, dim=-1) * window(X.device) / 1.5      # [B, T, NFFT]
    T = f.shape[1]
    y = F.fold(f.transpose(1, 2), (1, (T - 1) * HOP + NFFT), (1, NFFT), stride=(1, HOP))
    return y[:, 0, 0, NFFT - HOP: NFFT - HOP + length]


def level_norm(X):
    """Causal one-pole mean of the frame power over the modelled bins: num/den recursion
    (num = a num + e, den = a den + 1), done as a truncated convolution."""
    e = (X[..., :NBIN].abs() ** 2).mean(-1)                       # [B, T]
    a = math.exp(-1.0 / NORM_TAU_FRAMES)
    K = 8 * NORM_TAU_FRAMES
    k = a ** torch.arange(K - 1, -1, -1, device=X.device, dtype=e.dtype)
    num = F.conv1d(F.pad(e, (K - 1, 0)).unsqueeze(1), k.view(1, 1, -1)).squeeze(1)
    den = F.conv1d(F.pad(torch.ones_like(e), (K - 1, 0)).unsqueeze(1), k.view(1, 1, -1)).squeeze(1)
    return num / den + 1e-10                                      # [B, T] power


class Net(nn.Module):
    """mix 'gru': a bidirectional GRU across the bands of each frame (BSRNN); 'conv': a
    3-band convolution across them (all bands at once: cheap on the M7)"""
    def __init__(self, N=48, blocks=3, bh=24, layout='k20', mix='gru', shared_dec=False):
        super().__init__()
        self.N, self.nblk, self.bh, self.layout, self.mix, self.shared_dec = N, blocks, bh, layout, mix, shared_dec
        self.widths = WIDTHS = LAYOUTS[layout]
        K = len(WIDTHS)
        self.enc = nn.ModuleList(nn.Linear(2 * w, N) for w in WIDTHS)
        self.enc_ln = nn.ModuleList(nn.LayerNorm(N) for _ in WIDTHS)
        self.t_ln = nn.ModuleList(nn.LayerNorm(N) for _ in range(blocks))
        self.t_gru = nn.ModuleList(nn.GRU(N, N, batch_first=True) for _ in range(blocks))
        self.t_fc = nn.ModuleList(nn.Linear(N, N) for _ in range(blocks))
        self.b_ln = nn.ModuleList(nn.LayerNorm(N) for _ in range(blocks))
        if mix == 'gru':
            self.b_gru = nn.ModuleList(nn.GRU(N, bh, batch_first=True, bidirectional=True) for _ in range(blocks))
            self.b_fc = nn.ModuleList(nn.Linear(2 * bh, N) for _ in range(blocks))
        else:
            self.b_conv = nn.ModuleList(nn.Conv1d(N, N, 3, padding=1) for _ in range(blocks))
        self.dec_ln = nn.ModuleList(nn.LayerNorm(N) for _ in WIDTHS)
        self.dec1 = nn.ModuleList(nn.Linear(N, N) for _ in (WIDTHS[:1] if shared_dec else WIDTHS))
        self.dec2 = nn.ModuleList(nn.Linear(N, w) for w in WIDTHS)

    def macs_per_frame(self):
        N, bh, W = self.N, self.bh, self.widths; K = len(W)
        enc = sum(2 * w * N for w in W)
        band = 2 * 3 * bh * (N + bh) + 2 * bh * N if self.mix == 'gru' else 3 * N * N
        blk = K * (3 * N * 2 * N + N * N) + K * band
        dec = sum(N * N + N * w for w in W)
        return enc + self.nblk * blk + dec

    def features(self, X):
        p = level_norm(X)
        Xn = X[..., :NBIN] / p.sqrt().unsqueeze(-1)
        Xc = Xn * (Xn.abs() + 1e-8) ** (COMP - 1.0)
        return Xc, p

    def forward(self, X, h=None):
        """X [B, T, 145] complex -> gains [B, T, 145] in 0..1"""
        Xc, _ = self.features(X)
        B, T, _ = Xc.shape
        z, o = [], 0
        for i, w in enumerate(self.widths):
            f = torch.cat([Xc[..., o:o + w].real, Xc[..., o:o + w].imag], -1)
            z.append(self.enc_ln[i](self.enc[i](f))); o += w
        z = torch.stack(z, 2)                                     # [B, T, K, N]
        K, N = z.shape[2], z.shape[3]
        for b in range(self.nblk):
            y = self.t_ln[b](z).permute(0, 2, 1, 3).reshape(B * K, T, N)
            y, _ = self.t_gru[b](y)
            z = z + self.t_fc[b](y.reshape(B, K, T, N).permute(0, 2, 1, 3))
            y = self.b_ln[b](z).reshape(B * T, K, N)
            if self.mix == 'gru':
                y, _ = self.b_gru[b](y)
                z = z + self.b_fc[b](y.reshape(B, T, K, 2 * self.bh))
            else:
                z = z + self.b_conv[b](y.transpose(1, 2)).transpose(1, 2).reshape(B, T, K, N)
        g = []
        for i, w in enumerate(self.widths):
            y = torch.tanh(self.dec1[0 if self.shared_dec else i](self.dec_ln[i](z[:, :, i])))
            g.append(torch.sigmoid(self.dec2[i](y)))
        g = torch.cat(g, -1)                                      # [B, T, 121]
        return torch.cat([g, g[..., -1:].expand(B, T, X.shape[-1] - NBIN)], -1)

    def denoise(self, x):
        X = stft(x)
        return istft(X * self.forward(X), x.shape[-1])

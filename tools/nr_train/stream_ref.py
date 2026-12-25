"""Frame-by-frame float reference of the NR model, as the firmware runs it: a 96-sample
hop in, 96 finished samples out, all state carried between hops. Used to check that the
streaming form matches the trained (batch) model, and as the C port's specification.

  stream_ref.py MODEL.pt VAL.npz     compares against model.denoise on a few examples
"""
import sys, os, math, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import model as M

sig = lambda x: 1.0 / (1.0 + np.exp(-x))


def ln(x, w, b, eps=1e-5):
    m = x.mean(-1, keepdims=True); v = ((x - m) ** 2).mean(-1, keepdims=True)
    return (x - m) / np.sqrt(v + eps) * w + b


def gru(x, h, P, pre):
    """one PyTorch GRU step; x [n, I], h [n, H] (n independent sequences)"""
    gi = x @ P[pre + 'weight_ih_l0' + P['_sfx']].T + P[pre + 'bias_ih_l0' + P['_sfx']]
    gh = h @ P[pre + 'weight_hh_l0' + P['_sfx']].T + P[pre + 'bias_hh_l0' + P['_sfx']]
    H = h.shape[-1]
    r = sig(gi[:, :H] + gh[:, :H]); z = sig(gi[:, H:2 * H] + gh[:, H:2 * H])
    n = np.tanh(gi[:, 2 * H:] + r * gh[:, 2 * H:])
    return (1 - z) * n + z * h


class Stream:
    def __init__(self, sd, cfg):
        self.P = {k: v.detach().cpu().numpy().astype(np.float64) for k, v in sd.items()}
        self.N, self.B, self.bh = cfg['N'], cfg['blocks'], cfg['bh']
        self.W = M.LAYOUTS[cfg.get('layout', 'k20')]; self.mix = cfg.get('mix', 'gru'); self.sd = cfg.get('shared_dec', False)
        self.K = len(self.W)
        self.win = np.sqrt(0.5 - 0.5 * np.cos(2 * np.pi * np.arange(M.NFFT) / M.NFFT))
        self.inbuf = np.zeros(M.NFFT); self.ola = np.zeros(M.NFFT)
        self.ht = np.zeros((self.B, self.K, self.N))
        self.a = math.exp(-1.0 / M.NORM_TAU_FRAMES); self.num = 0.0; self.den = 0.0

    def gains(self, X):
        P, N, K = self.P, self.N, self.K
        e = np.mean(np.abs(X[:M.NBIN]) ** 2)
        self.num = self.a * self.num + e; self.den = self.a * self.den + 1.0
        p = self.num / self.den + 1e-10
        Xn = X[:M.NBIN] / math.sqrt(p)
        Xc = Xn * (np.abs(Xn) + 1e-8) ** (M.COMP - 1.0)
        z = np.zeros((K, N)); o = 0
        for i, w in enumerate(self.W):
            f = np.concatenate([Xc[o:o + w].real, Xc[o:o + w].imag]); o += w
            y = P[f'enc.{i}.weight'] @ f + P[f'enc.{i}.bias']
            z[i] = ln(y, P[f'enc_ln.{i}.weight'], P[f'enc_ln.{i}.bias'])
        for b in range(self.B):
            y = ln(z, P[f't_ln.{b}.weight'], P[f't_ln.{b}.bias'])
            P['_sfx'] = ''
            self.ht[b] = gru(y, self.ht[b], P, f't_gru.{b}.')
            z = z + self.ht[b] @ P[f't_fc.{b}.weight'].T + P[f't_fc.{b}.bias']
            y = ln(z, P[f'b_ln.{b}.weight'], P[f'b_ln.{b}.bias'])
            if self.mix == 'conv':
                Wc = P[f'b_conv.{b}.weight']                 # [N, N, 3]
                yp = np.concatenate([np.zeros((1, N)), y, np.zeros((1, N))])
                z = z + sum(yp[t:t + K] @ Wc[:, :, t].T for t in range(3)) + P[f'b_conv.{b}.bias']
                continue
            fw = np.zeros((K, self.bh)); bw = np.zeros((K, self.bh)); h = np.zeros((1, self.bh))
            for k in range(K):
                P['_sfx'] = ''; h = gru(y[k:k + 1], h, P, f'b_gru.{b}.'); fw[k] = h[0]
            h = np.zeros((1, self.bh))
            for k in range(K - 1, -1, -1):
                P['_sfx'] = '_reverse'; h = gru(y[k:k + 1], h, P, f'b_gru.{b}.'); bw[k] = h[0]
            z = z + np.concatenate([fw, bw], 1) @ P[f'b_fc.{b}.weight'].T + P[f'b_fc.{b}.bias']
        g = []
        for i, w in enumerate(self.W):
            j = 0 if self.sd else i
            y = np.tanh(P[f'dec1.{j}.weight'] @ ln(z[i], P[f'dec_ln.{i}.weight'], P[f'dec_ln.{i}.bias']) + P[f'dec1.{j}.bias'])
            g.append(sig(P[f'dec2.{i}.weight'] @ y + P[f'dec2.{i}.bias']))
        g = np.concatenate(g)
        return np.concatenate([g, np.full(M.NFFT // 2 + 1 - M.NBIN, g[-1])])

    def hop(self, x):
        """96 new samples in -> 96 finished samples out, NFFT - HOP samples late"""
        self.inbuf = np.concatenate([self.inbuf[M.HOP:], x])
        X = np.fft.rfft(self.inbuf * self.win)
        Y = X * self.gains(X)
        self.ola += np.fft.irfft(Y, M.NFFT) * self.win / 1.5
        out = self.ola[:M.HOP].copy()
        self.ola = np.concatenate([self.ola[M.HOP:], np.zeros(M.HOP)])
        return out


def main():
    import torch
    ck = torch.load(sys.argv[1], map_location='cpu')
    net = M.Net(**ck['cfg']); net.load_state_dict(ck['state']); net.eval()
    d = np.load(sys.argv[2])
    for i in range(3):
        x = d['x'][i].astype(np.float64)
        st = Stream(ck['state'], ck['cfg'])
        y = np.concatenate([st.hop(x[k:k + M.HOP]) for k in range(0, len(x) - M.HOP + 1, M.HOP)])
        with torch.no_grad():
            ref = net.denoise(torch.from_numpy(x[None].astype(np.float32)))[0].numpy()
        lat = M.NFFT - M.HOP                         # the stream is this late
        a, b = y[lat:], ref[:len(y) - lat]
        print(f'example {i}: stream vs batch error {20 * np.log10(np.linalg.norm(a - b) / np.linalg.norm(b) + 1e-20):.1f} dB')


if __name__ == '__main__':
    main()

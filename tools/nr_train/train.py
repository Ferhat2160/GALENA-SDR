"""Train the Cooee NR model.

  train.py OUT_DIR --speech A.i16 [B.i16 ...] --noise noise.f16 [--N 48 --blocks 3 --bh 24]
           [--steps 40000] [--teacher DIR]

Writes OUT_DIR/model.pt (best validation) and OUT_DIR/log.txt. The validation set
(OUT_DIR/../val.npz, made once with a fixed seed) is shared by every run and by v3_eval.py.
"""
import argparse, os, sys, time, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # run with python -I
import numpy as np, torch
from torch.utils.data import IterableDataset, DataLoader
import sim, model as M

SEG = int(4.0 * sim.FS)
SKIP = 30                                         # frames left out of the loss (settling)


class Stream(IterableDataset):
    def __init__(self, sp, nz, seed):
        self.sp, self.nz, self.seed = sp, nz, seed

    def __iter__(self):
        wi = torch.utils.data.get_worker_info()
        rng = np.random.default_rng(self.seed + (wi.id if wi else 0) * 7919)
        b = sim.Banks(self.sp, self.nz, 'train')
        while True:
            yield sim.example(b, rng, SEG)


def val_set(path, sp, nz, n=256):
    if not os.path.exists(path):
        rng = np.random.default_rng(12345); b = sim.Banks(sp, nz, 'val')
        xs, ss = zip(*(sim.example(b, rng, SEG) for _ in range(n)))
        np.savez(path, x=np.stack(xs), s=np.stack(ss))
    d = np.load(path)
    return torch.from_numpy(d['x']), torch.from_numpy(d['s'])


def spec_loss(Y, S, p):
    """compressed magnitude + compressed complex error, on spectra divided by the level"""
    q = p.sqrt().unsqueeze(-1)
    Yn, Sn = Y[:, SKIP:, :M.NBIN] / q[:, SKIP:], S[:, SKIP:, :M.NBIN] / q[:, SKIP:]
    ya, sa = (Yn.abs() + 1e-8) ** 0.3, (Sn.abs() + 1e-8) ** 0.3
    mag = ((ya - sa) ** 2).mean()
    cpx = ((Yn * ya / (Yn.abs() + 1e-8) - Sn * sa / (Sn.abs() + 1e-8)).abs() ** 2).mean()
    return mag + 0.3 * cpx


def si_sdr(y, s):
    y, s = y[..., SKIP * M.HOP:-192], s[..., SKIP * M.HOP:-192]   # tail: incomplete overlap
    a = (y * s).sum(-1, keepdim=True) / ((s * s).sum(-1, keepdim=True) + 1e-12)
    e = y - a * s
    return 10 * torch.log10(((a * s) ** 2).sum(-1) / ((e ** 2).sum(-1) + 1e-12) + 1e-12)


def evaluate(net, vx, vs, dev):
    net.eval(); out = []
    with torch.no_grad():
        for i in range(0, len(vx), 64):
            x, s = vx[i:i + 64].to(dev), vs[i:i + 64].to(dev)
            out.append(torch.stack([si_sdr(net.denoise(x), s), si_sdr(x, s)], 1).cpu())
    net.train()
    o = torch.cat(out); keep = vs[:, SKIP * M.HOP:].abs().amax(1) > 0   # speech examples only
    return o[keep, 0].mean().item(), o[keep, 1].mean().item()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--speech', nargs='+', required=True); ap.add_argument('--noise', required=True)
    ap.add_argument('--N', type=int, default=48); ap.add_argument('--blocks', type=int, default=3); ap.add_argument('--bh', type=int, default=24); ap.add_argument('--layout', default='k20'); ap.add_argument('--mix', default='gru'); ap.add_argument('--shared_dec', type=int, default=0)
    ap.add_argument('--distill', default=None); ap.add_argument('--init', default=None); ap.add_argument('--alpha', type=float, default=1.0)
    ap.add_argument('--steps', type=int, default=40000); ap.add_argument('--batch', type=int, default=32); ap.add_argument('--lr', type=float, default=2e-3); ap.add_argument('--workers', type=int, default=12)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    dev = 'cuda'
    torch.manual_seed(0)
    net = M.Net(a.N, a.blocks, a.bh, a.layout, a.mix, bool(a.shared_dec)).to(dev)
    if a.init:                                     # fine-tune from a checkpoint of the same shape
        net.load_state_dict(torch.load(a.init, map_location=dev, weights_only=False)['state'])
    npar = sum(p.numel() for p in net.parameters())
    log = open(os.path.join(a.out, 'log.txt'), 'a')
    def say(*m):
        s = ' '.join(str(x) for x in m); print(s, flush=True); log.write(s + '\n'); log.flush()
    say(f'N {a.N} blocks {a.blocks} bh {a.bh} {a.layout} {a.mix}: {npar} params, {net.macs_per_frame() / 1e6:.2f} M MAC/frame, {net.macs_per_frame() * 100 / 1e6:.0f} M MAC/s')
    vx, vs = val_set(os.path.join(os.path.dirname(os.path.abspath(a.out)), 'val.npz'), a.speech, a.noise)
    dl = DataLoader(Stream(a.speech, a.noise, int(time.time())), batch_size=a.batch, num_workers=a.workers, prefetch_factor=4)
    opt = torch.optim.AdamW(net.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.LambdaLR(opt, lambda k: min(1, k / 1000) * 0.5 * (1 + math.cos(math.pi * min(k, a.steps) / a.steps)))
    if a.distill:                                  # v3-labelled set (gen_distill.py), in RAM
        DX = torch.from_numpy(np.load(os.path.join(a.distill, 'x.npy')))
        DS = torch.from_numpy(np.load(os.path.join(a.distill, 's.npy')))
        DV = torch.from_numpy(np.load(os.path.join(a.distill, 'v3.npy')))
        say(f'distill: {len(DX)} v3-labelled examples, alpha {a.alpha}')
        drng = np.random.default_rng(5)
    best, t0, run = -1e9, time.time(), 0.0
    for k, (x, s) in enumerate(dl, 1):
        x, s = x.to(dev, non_blocking=True), s.to(dev, non_blocking=True)
        X, S = M.stft(x), M.stft(s)
        g = net(X)
        _, p = net.features(X)
        loss = spec_loss(X * g, S, p)
        if a.distill:                              # as many teacher examples: clean target + alpha * v3
            ix = torch.from_numpy(drng.integers(0, len(DX), a.batch))
            dx, ds, dv = DX[ix].to(dev), DS[ix].to(dev), DV[ix].to(dev)
            DXs = M.stft(dx); gd = net(DXs); _, pd = net.features(DXs)
            loss = 0.5 * (loss + spec_loss(DXs * gd, M.stft(ds), pd) + a.alpha * spec_loss(DXs * gd, M.stft(dv), pd))
        opt.zero_grad(set_to_none=True); loss.backward()
        torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0); opt.step(); sched.step()
        run = 0.98 * run + 0.02 * loss.item() if k > 1 else loss.item()
        if k % 1000 == 0 or k == a.steps:
            v, v0 = evaluate(net, vx, vs, dev)
            say(f'step {k} loss {run:.4f} val SI-SDR {v:.2f} dB (noisy {v0:.2f}, +{v - v0:.2f}) {time.time() - t0:.0f} s')
            if v > best:
                best = v; torch.save({'cfg': dict(N=a.N, blocks=a.blocks, bh=a.bh, layout=a.layout, mix=a.mix, shared_dec=bool(a.shared_dec)), 'state': net.state_dict()}, os.path.join(a.out, 'model.pt'))
        if k >= a.steps: break
    say(f'best val SI-SDR {best:.2f} dB')


if __name__ == '__main__':
    main()

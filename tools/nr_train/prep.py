"""Build the training banks at 9.6 kHz (the model's rate).

  prep.py speech LIBRISPEECH_DIR OUT.i16   all FLAC under the dir, concatenated (int16, peak-safe)
  prep.py noise  CHAN_DIR OUT.f16           the iq_chan channel files listed in chan_stats.tsv,
                                            each scaled to unit RMS, concatenated (float16);
                                            writes OUT.idx (start, length, kind per channel)
"""
import sys, os, glob, numpy as np, soundfile as sf
from scipy.signal import resample_poly
from concurrent.futures import ProcessPoolExecutor

def load_flac(f):
    x, fs = sf.read(f, dtype='float32')
    assert fs == 16000
    return resample_poly(x, 3, 5).astype(np.float32)

def speech(root, out):
    files = sorted(glob.glob(os.path.join(root, '**/*.flac'), recursive=True))
    n = 0
    with open(out, 'wb') as o, ProcessPoolExecutor(14) as ex:
        for y in ex.map(load_flac, files, chunksize=16):
            o.write(np.clip(y * 32767, -32768, 32767).astype(np.int16).tobytes()); n += len(y)
    print(f'{len(files)} files, {n / 9600 / 3600:.2f} h -> {out}')

def noise(root, out):
    rows = [l.split('\t') for l in open(os.path.join(root, 'chan_stats.tsv')).read().splitlines()]
    pos = 0
    with open(out, 'wb') as o, open(out + '.idx', 'w') as ix:
        for r in rows:
            x = np.fromfile(os.path.join(root, r[0]), np.float32)[16000:]   # filter settling
            y = resample_poly(x, 3, 5)
            y /= np.sqrt(np.mean(y ** 2)) + 1e-12
            o.write(y.astype(np.float16).tobytes())
            ix.write(f'{pos}\t{len(y)}\t{r[4]}\t{r[0]}\n'); pos += len(y)
    print(f'{len(rows)} channels, {pos / 9600 / 3600:.2f} h -> {out}')

if __name__ == '__main__':
    {'speech': speech, 'noise': noise}[sys.argv[1]](sys.argv[2], sys.argv[3])

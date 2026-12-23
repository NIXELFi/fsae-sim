"""Cut the real engine into crank-synchronous cycles. The sim now plays
build_tables.py's bank; this one supplies its idle.

    python build_bank.py <sweep.wav> <idle.wav> --sweep 6.45 16.95 --idle 4.3 6.6 \
        [--match a.wav:t0:t1 ...] -o idle-bank.bin

The sweep is one slow rev from fast idle to the limiter. The crank phase is
recovered from the firing order (two passes of heterodyne and correct), every
720 degrees is resampled to CYCLE samples, so cycle k of the bank starts at the
same cam angle as cycle 0, and each is stored at unit loudness with its rpm.
`--match` clips (the car driving, open air) set a gentle EQ that takes the
garage out: the median third-octave shape of the clips, bounded to -11..+5 dB.

File: "ENGC", u32 version, u32 cycles, u32 samples per cycle, f32 rpm[], i16 pcm[].
"""
import argparse, struct
import numpy as np
from scipy.io import wavfile
from scipy.signal import firwin2, fftconvolve, butter, sosfiltfilt, welch
import audiolib as al

CYCLE = 1024

def load(p):
    sr, x = wavfile.read(p)
    x = x.astype(np.float64) / (32768 if x.dtype == np.int16 else 1)
    return sr, (x.mean(1) if x.ndim > 1 else x)

def phase_track(x, sr, t, rpm):
    """Crank revolutions at every sample, from a rough rpm track."""
    n = np.arange(len(x)) / sr
    r = np.interp(n, t, rpm)
    rev = np.cumsum(r) / 60 / sr
    for bw in (12.0, 6.0, 4.0):
        z = x * np.exp(-2j * np.pi * 2 * rev)
        sos = butter(2, bw, fs=sr, output="sos")
        z = sosfiltfilt(sos, z.real) + 1j * sosfiltfilt(sos, z.imag)
        ph = np.unwrap(np.angle(z))
        ph = sosfiltfilt(butter(2, bw, fs=sr, output="sos"), ph)
        rev = rev + ph / (2 * np.pi * 2)
    return rev

def cut(x, sr, rev):
    k0, k1 = int(np.ceil(rev[0] / 2)), int(np.floor(rev[-1] / 2))
    grid = np.arange((k1 - k0) * CYCLE) * (2 / CYCLE) + 2 * k0
    at = np.interp(grid, rev, np.arange(len(x)))
    # band-limit to the grid's own Nyquist is not needed: a cycle holds 1024
    # samples and the slowest one lasts 27 ms (38 kHz)
    from scipy.ndimage import map_coordinates
    y = map_coordinates(x, [at], order=3, mode="nearest").reshape(-1, CYCLE)
    edge = np.interp(2 * np.arange(k0, k1 + 1), rev, np.arange(len(x))) / sr
    return y, 120 / np.diff(edge)

def bands(x, sr):
    f, p = welch(x, sr, nperseg=4096)
    fc = 1000 * 2 ** (np.arange(-9, 11) / 3)                # 125 Hz to 10 kHz
    return fc, np.array([10 * np.log10(p[(f >= c / 1.122) & (f < c * 1.122)].mean() + 1e-15) for c in fc])

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("sweep"); ap.add_argument("idle")
    ap.add_argument("--sweep", dest="sw", nargs=2, type=float, required=True)
    ap.add_argument("--idle", dest="il", nargs=2, type=float, required=True)
    ap.add_argument("--sweep-rpm", nargs="+", default=["4500", "13600"], help="rpm, or t:rpm points")
    ap.add_argument("--idle-rpm", type=float, default=2690)
    ap.add_argument("--match", nargs="*", default=[])
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args()

    sr, x = load(a.sweep)
    pts = np.array([[float(v) for v in p.split(":")] for p in a.sweep_rpm])
    pad = 0.15
    i0, i1 = int((a.sw[0] - pad) * sr), int((a.sw[1] + 0.02) * sr)
    seg = x[i0:i1]
    seg = sosfiltfilt(butter(3, 55, "hp", fs=sr, output="sos"), seg)

    if a.match:
        # Against the part of the sweep at the revs the car is driven at.
        tt = np.arange(len(seg)) / sr + a.sw[0] - pad
        fc, own = bands(seg[np.interp(tt, pts[:, 0], pts[:, 1]) > 9000], sr)
        oth = []
        for m in a.match:
            p, t0, t1 = m.rsplit(":", 2); s2, y = load(p)
            _, b = bands(y[int(float(t0) * s2):int(float(t1) * s2)], s2); oth.append(b - b.mean())
        d = np.median(oth, 0) - (own - own.mean())
        d = np.convolve(np.pad(d, 2, mode="edge"), [.1, .2, .4, .2, .1], "valid")
        d = np.clip(d, -11, 5)
        print("eq dB", dict(zip(fc.round().astype(int).tolist(), d.round(1).tolist())))
        h = firwin2(2047, np.r_[0, fc, sr / 2] / (sr / 2), 10 ** (np.r_[d[0], d, d[-1]] / 20))
        eq = lambda s: fftconvolve(s, h, "same")
    else:
        eq = lambda s: s

    rev = phase_track(seg, sr, pts[:, 0] - a.sw[0] + pad, pts[:, 1])
    cyc, rpm = cut(eq(seg), sr, rev)
    si, xi = load(a.idle)
    idle = xi[int(a.il[0] * si):int(a.il[1] * si)]
    idle = sosfiltfilt(butter(3, 55, "hp", fs=si, output="sos"), idle)
    revi = phase_track(idle, si, [0, a.il[1] - a.il[0]], [a.idle_rpm] * 2)
    ci, ri = cut(idle, si, revi)
    # The idle's cam phase is only known to a firing: take the turn that lines
    # its average cycle up with the bottom of the sweep.
    A, B = np.fft.rfft(ci.mean(0)), np.fft.rfft(cyc[:20].mean(0))
    B[60:] = 0
    cc = np.fft.irfft(np.conj(A) * B, CYCLE); ci = np.roll(ci.ravel(), int(np.argmax(cc))).reshape(ci.shape)   # as one signal, so the joins stay joined
    print("sweep", len(cyc), "cycles", rpm[0].round(), "to", rpm[-1].round(), "| idle", len(ci), ri.mean().round())
    allc, allr = np.vstack([ci, cyc]), np.r_[ri, rpm]
    order = np.r_[np.arange(len(ci)), len(ci) + np.arange(len(cyc))]
    allc, allr = allc[order], allr[order]
    # Unit loudness against a slow local mean, so a single loud cycle stays loud.
    rms = np.sqrt((allc ** 2).mean(1)); n = len(ci)
    sm = np.r_[np.full(n, np.sqrt((rms[:n] ** 2).mean())), np.sqrt(np.convolve(np.pad(rms[n:] ** 2, 10, mode="edge"), np.ones(21) / 21, "valid"))]
    allc = allc / sm[:, None] * 0.16
    print("peak", np.abs(allc).max().round(2))
    # how steady is the cam phase: neighbouring cycles must agree
    c = [np.corrcoef(allc[k], allc[k + 1])[0, 1] for k in range(len(allc) - 1)]
    far = [np.corrcoef(allc[k], allc[k + 12])[0, 1] for k in range(n, len(allc) - 12)]
    print("cycle-to-cycle correlation, median", np.median(c).round(3), " 12 apart", np.median(far).round(3))
    pcm = np.clip(np.round(allc * 32767), -32768, 32767).astype("<i2")
    with open(a.out, "wb") as f:
        f.write(struct.pack("<4sIIII", b"ENGC", 1, len(pcm), CYCLE, n)); f.write(allr.astype("<f4").tobytes()); f.write(pcm.tobytes())

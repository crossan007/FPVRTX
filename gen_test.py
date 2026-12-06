#!/usr/bin/env python3
"""Generate a synthetic analog-FPV test signal: NTSC colour bars + grey ramp,
interlaced sync, FM-modulated, as hackrf_transfer-style int8 IQ at 20 MS/s.

usage: gen_test.py OUT.iq [seconds] [snr_db] [deviation_MHz] [invert] [amplitude] [seed]

The same arguments always produce the same file (the noise is seeded).
"""
import sys

import numpy as np
from scipy.signal import resample_poly

out = sys.argv[1]
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
snr_db = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0
dev_mhz = float(sys.argv[4]) if len(sys.argv) > 4 else 4.0
invert = int(sys.argv[5]) if len(sys.argv) > 5 else 0
amp = float(sys.argv[6]) if len(sys.argv) > 6 else 40.0
seed = int(sys.argv[7]) if len(sys.argv) > 7 else 1
rng = np.random.default_rng(seed)

FS4 = 315e6 / 88 * 4          # 4*fsc
SPL = 910
us = lambda t: int(round(t * 1e-6 * FS4))
HSYNC, EQ, HALF = us(4.7), us(2.3), SPL // 2
BROAD = HALF - us(4.7)

bars = [(.75, .75, .75), (.75, .75, 0), (0, .75, .75), (0, .75, 0),
        (.75, 0, .75), (.75, 0, 0), (0, 0, .75)]
act0, act1 = us(10.9), us(62.0)


def active_line(n0, line_no):
    """composite IRE samples for the active part of a line (absolute sample index n0)."""
    n = np.arange(act0, act1)
    ph = np.pi / 2 * (n0 + n)                       # subcarrier phase, continuous
    x = np.full(n.shape, 7.5)
    if line_no % 262 < 150:                          # colour bars
        idx = ((n - act0) * 7 // (act1 - act0)).clip(0, 6)
        rgb = np.array(bars)[idx]
        Y = rgb @ [0.299, 0.587, 0.114]
        U = 0.492 * (rgb[:, 2] - Y)
        V = 0.877 * (rgb[:, 0] - Y)
        x = 7.5 + 92.5 * Y + 92.5 * (U * np.sin(ph) + V * np.cos(ph))
    else:                                            # grey ramp, black to white
        x = 7.5 + 92.5 * (n - act0) / (act1 - act0)
    return n, x


def frame(nbase):
    f = np.zeros(SPL * 525)
    for hl in range(1050):
        line, half = divmod(hl, 2)
        s = line * SPL + half * HALF
        vint = hl < 18 or 525 <= hl < 543
        if vint:
            k = hl if hl < 18 else hl - 525
            w = BROAD if 6 <= k < 12 else EQ
            f[s:s + w] = -40
        elif half == 0:
            f[s:s + HSYNC] = -40
            # colour burst
            n = np.arange(us(5.3), us(5.3) + 36)
            f[s + n] = -20 * np.sin(np.pi / 2 * (nbase + s + n))
            lno = line + 1
            if (21 <= lno <= 262) or (284 <= lno <= 525):
                n, x = active_line(nbase + s, lno if lno < 263 else lno - 263)
                f[s + n] = x
    return f


nframes = int(np.ceil(secs * 29.97))
comp = np.concatenate([frame(i * SPL * 525) for i in range(nframes)])
comp = resample_poly(comp, 88, 63)                   # 4fsc -> 20 MS/s
# FM: map IRE -40..100 to -dev..+dev
f = (comp - 30) / 70 * dev_mhz * 1e6
if invert:
    f = -f
phase = np.cumsum(2 * np.pi * f / 20e6)
z = np.exp(1j * phase)
sig_rms = 1.0
noise = (rng.standard_normal(len(z)) + 1j * rng.standard_normal(len(z))) / np.sqrt(2) * 10 ** (-snr_db / 20)
z = z + noise + 0.05 * (1 + 1j)                      # plus a DC offset like the HackRF's
z *= amp
iq = np.empty(2 * len(z), dtype=np.int8)
iq[0::2] = np.clip(np.round(z.real), -127, 127)
iq[1::2] = np.clip(np.round(z.imag), -127, 127)
iq[: int(secs * 20e6) * 2].tofile(out)
print(f"wrote {out}: {secs}s, snr {snr_db} dB, dev ±{dev_mhz} MHz, invert {invert}")

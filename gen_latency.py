#!/usr/bin/env python3
"""Generate a synthetic test signal for fpvrx's latency test (--latency): a grey picture with three
patches flashing the latency sequence (the same 8-bit LFSR as fpvrx, 1/30 s per state, from t = 0),
the first undelayed (the "direct view"), the others delayed. Monochrome NTSC, FM-modulated, as
int8 IQ at 20 MS/s.

usage: gen_latency.py OUT.iq [seconds] [snr_db] [delay_ms ...] [--glow=IRE]
       (defaults: 2.5 s, 20 dB, delays 70 and 35 ms; --glow: the whole background follows the
       flash by +-IRE, undelayed, like a room lit by it or a camera's exposure pumping)

Patches, in field lines (of the 240 shown from line 20) and fractions of the line:
  direct   x 0.10-0.30, lines  40-90
  copy 1   x 0.40-0.60, lines 110-160   (first delay)
  copy 2   x 0.70-0.90, lines 180-230   (second delay)
Each line takes the flash as a camera exposing for one field and scanning top to bottom would. The same
arguments always give the same file (the noise is seeded).
"""
import sys

import numpy as np
from scipy.signal import resample_poly

glow = 0.0
args = []
for a in sys.argv[1:]:
    if a.startswith("--glow="):
        glow = float(a.split("=", 1)[1])
    else:
        args.append(a)
out = args[0]
secs = float(args[1]) if len(args) > 1 else 2.5
snr_db = float(args[2]) if len(args) > 2 else 20.0
delays = [float(d) / 1e3 for d in args[3:]] or [0.070, 0.035]
rng = np.random.default_rng(7)

STEP, N = 1 / 30, 255
seq = []
s = 1
for _ in range(N):
    seq.append(s & 1)
    fb = (s ^ (s >> 2) ^ (s >> 3) ^ (s >> 4)) & 1
    s = (s >> 1) | (fb << 7)
seq = np.array(seq)


EXPO = 1001 / 60000           # camera exposure: one field


def flash(t):
    """the flash as the camera records it at time t: averaged over the exposure before t"""
    k = int(np.floor(t / STEP))
    b = k * STEP
    if t - EXPO >= b:
        return seq[k % N]
    return (seq[k % N] * (t - b) + seq[(k - 1) % N] * (b - (t - EXPO))) / EXPO


FS4 = 315e6 / 88 * 4          # 4*fsc
SPL = 910
us = lambda t: int(round(t * 1e-6 * FS4))
HSYNC, EQ, HALF = us(4.7), us(2.3), SPL // 2
BROAD = HALF - us(4.7)
act0, act1 = us(10.9), us(62.0)
VSTART = 20                   # fpvrx's first field line shown
patches = [(0.10, 0.30, 40, 90, 0.0)] + [(x0, x1, l0, l1, d) for (x0, x1, l0, l1), d in
                                         zip([(0.40, 0.60, 110, 160), (0.70, 0.90, 180, 230)], delays)]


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
            lno = line + 1
            if (21 <= lno <= 262) or (284 <= lno <= 525):
                fl = lno if lno < 263 else lno - 263          # line within the field
                t = (nbase + s) / FS4
                x = np.full(act1 - act0, 30.0 + glow * (2 * flash(t) - 1))   # grey background
                for x0, x1, l0, l1, d in patches:
                    if VSTART + l0 <= fl < VSTART + l1:
                        a, b = act0 + int(x0 * (act1 - act0)), act0 + int(x1 * (act1 - act0))
                        x[a - act0:b - act0] = 7.5 + 92.5 * flash(t - d)
                f[s + act0:s + act1] = x
    return f


nframes = int(np.ceil(secs * 29.97))
comp = np.concatenate([frame(i * SPL * 525) for i in range(nframes)])
comp = resample_poly(comp, 88, 63)                   # 4fsc -> 20 MS/s
fm = (comp - 30) / 70 * 4e6                          # +-4 MHz deviation
z = np.exp(1j * np.cumsum(2 * np.pi * fm / 20e6))
z = z + (rng.standard_normal(len(z)) + 1j * rng.standard_normal(len(z))) / np.sqrt(2) * 10 ** (-snr_db / 20)
z *= 40
iq = np.empty(2 * len(z), dtype=np.int8)
iq[0::2] = np.clip(np.round(z.real), -127, 127)
iq[1::2] = np.clip(np.round(z.imag), -127, 127)
iq[: int(secs * 20e6) * 2].tofile(out)
print(f"wrote {out}: {secs}s, snr {snr_db} dB, copies delayed {[round(d * 1e3, 1) for d in delays]} ms, glow {glow}")

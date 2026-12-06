# fpvrx handoff (6 Dec 2026)

For a new Claude session picking up this project. Read `CLAUDE.md` first: it has the build/test rules, the code map and the "things that bit us" list. `README.md` is the user-facing view. This file covers what those don't: how to work with the user, where the work stands, and the measurement tools (which lived in a temp folder that may be gone).

## Working with the user

- **Never `git add` or `git commit` unless the user says so in that session.** Make changes in the working tree only. They usually test live first, then say "commit".
- **Before anything that needs the drone's signal, ask the user to turn the VTX on and wait for them to confirm.** That covers `fpv.sh`, `--scan`, captures and live tests. The VTX overheats on the bench and is usually off. Offline work (`make test`, decoding dumps, `--replay`) needs no signal.
- **How live tests go:** the user runs `FPVRX_TIMING=1 ./fpv.sh`, often recording (`r`), walks the drone around, then pastes the console log. Analyse the log, the recording in `recordings/`, and any auto-saved `-weak`/`-synclost` dumps in `dumps/`.
- **Judge changes by measurement**, on `tests/data/drone-good.iq` (strong) and the weak dumps, not by eye alone. The user values low latency (the `lag` stat) as much as picture quality.
- The user's drone is on **R8, 5917 MHz**. The workstation is a Xeon E5-2650 v2: AVX but no AVX2/FMA. The desktop is Wayland.

## State

Everything is committed. The working tree is clean apart from this file.

| commit | what |
|---|---|
| 46cbf7d | lag ~30 → ~10 ms (2^17-sample blocks, vectorised decode/deinterlace, `par_for` pool); gain-scan and shutdown fixes |
| 57abb34 | temporal noise reduction and sparkle repair (`tnr_field`, `--tnr`, default 0.7) |
| 1d1ff25 | channel filter before the FM detector (`--chan-bw`, default 5.5 MHz, cutoff follows the measured deviation) |

All 19 checks in `make test` pass.

## Recent findings

### Channel filter (1d1ff25)
- **What it does:** a 31-tap low-pass on I/Q after DC removal.
- **Cutoff:** set by `sync_thr` from the sync-tip and peak-white frequencies: peak + 3 MHz, at least `--chan-bw`, off above 8 MHz.
  - The user's VTX peaks at 2.2–2.9 MHz, so the cutoff is ±5.5–6.0 MHz.
  - The synthetic test signals (±6 MHz deviation) leave it off.
- **Live test:** in the 00:52 run it switched on within 10 ms of lock.
  - It then flipped between ±5.5 and ±6.0 MHz a few times when the carrier drifted 200–350 kHz off-centre in fades. This is harmless, just log noise.
  - **Possible small fix:** more hysteresis, e.g. change only on a ≥1 MHz difference, or only when widening.
- **Results:** sparkle −10..−32% on the weak dumps; frames that the unfiltered decode drops in fades are kept; about +1 ms of lag.
  - On the 00:52:35 weak dump: filter alone −20% sparkle; filter + TNR −42%; worst stretches 6.5% → 1.7%.
- **A tracking filter was tried offline and did no better** (a narrow band following the carrier: mix down by the smoothed instantaneous frequency, low-pass, add the estimate back). Don't repeat it without a new idea.

### Real goggles vs fpvrx (same flight, 00:52)
- **Files:** `recordings/VID00001.AVI` (goggles DVR: 640×480 MJPEG, 29.8 fps, 17.5 s) and `recordings/fpv-20261206-005225-R8-5917MHz.mp4` (ours; `-stats.mp4` has the overlays).
- **Alignment:** ours = goggles + 6.17 s (185 frames at 30 fps), stable ±1 frame.
- **Noise:** the goggles are far cleaner in the weak stretch (goggles 3–12 s, our 9–18 s): worst-second sparkle 0.13% vs our 0.94%. The likely cause is front-end noise figure and antenna placement, not DSP: click rate is exponential in CNR, so a few dB explains it.
- **Detail:** ours is much sharper (horizontal gradient p99 68.6 vs 43.6). The goggles' DVR is soft and low-contrast.
- **Contrast:** ours clips more highlights. `--white 110` is an option if the user wants highlight headroom.
- **Recommended next hardware step:** a 5.8 GHz LNA (preamp) ahead of the HackRF. Discussed earlier; the specific model suggested wasn't carried over.

### Lag
- **Replay** (`--replay`, `FPVRX_TIMING=1`): ~10 ms.
- **Live:** 11–13 ms.
- **NVENC:** it was unavailable in the last run (the driver/library mismatch noted in CLAUDE.md; a reboot fixes it). Recording fell back to libx264 on the CPU, which added ~1 ms (`pipe write`, `osd+rec`).

## Open items / ideas

1. Channel-filter hysteresis (above). Small.
2. **Preamp / LNA:** biggest remaining win for weak signal. If the user gets one that's powered over the antenna cable, add a `--bias-tee` option (libhackrf `hackrf_set_antenna_enable`; declare the prototype at the top of fpvrx.c, since there's no -dev package).
3. **Diversity:** a second receive chain, picking the better signal per line. Only an idea.
4. The `c` (rescan) and `a` (auto-rescan) keys are still **untested live**. They need the VTX on.
5. Optional: highlight headroom (`--white`), if the user prefers the goggles' look.

## Measurement tools

These were in the session's temp folder and may be gone. Recreate them as needed; all read fpvrx output (`./fpvrx --tnr 0 < dump.iq > out.rgb`, 740×480 rgb24 frames).

**Comparing filter settings:** decode the same dump with the setting on and off, e.g. `--chan-bw 0`, `--tnr 0`.

**Sparkle metric (`sparkle2.py`):** counts isolated dots only. The older vertical-median metric counted picture edges and hid real improvements. Compare frame counts too: a better decode keeps frames in fades, which shifts index alignment.

```python
"""usage: sparkle2.py A.rgb [B.rgb ...]; 'bad-frames' = mean over the first file's worst 20% (index-aligned)"""
import sys, numpy as np
from scipy.ndimage import median_filter
W, H, THR = 740, 480, 40
def per_frame(path):
    b = open(path, 'rb').read(); n = len(b) // (W * H * 3)
    f = np.frombuffer(b[:n * W * H * 3], np.uint8).reshape(n, H, W, 3)[:, ::2, 8:-8].astype(np.float32)
    Y = f @ np.array([0.299, 0.587, 0.114], np.float32)
    mid = Y[:, 1:-1]
    vm = np.median(np.stack([Y[:, :-2], mid, Y[:, 2:]]), axis=0)
    hm = median_filter(mid, size=(1, 1, 15), mode='nearest')
    imp = (np.abs(mid - vm) > THR) & (np.abs(mid - hm) > THR)
    return imp[:, 6:-6].mean(axis=(1, 2)) * 100
P = [per_frame(p) for p in sys.argv[1:]]
n = min(len(p) for p in P); top = np.argsort(P[0][:n])[-max(1, n // 5):]
for path, p in zip(sys.argv[1:], P):
    print(f"{path:28s} sparkle2 {p.mean():6.3f}%  p90 {np.percentile(p, 90):6.3f}  worst {p.max():6.3f}  bad-frames {p[:n][top].mean():6.3f}")
```

**Picture metrics (`xc.py`):** false colour on white, edge energy (p99 horizontal gradient), grain (median |Laplacian|). Use stdin.

```python
import sys, numpy as np
W,H=740,480
b=sys.stdin.buffer.read(); n=len(b)//(W*H*3)
f=np.frombuffer(b[:n*W*H*3],np.uint8).reshape(n,H,W,3).astype(np.float32)[:, ::2]
R,G,B=f[...,0],f[...,1],f[...,2]
Y=.299*R+.587*G+.114*B; U=-.147*R-.289*G+.436*B; V=.615*R-.515*G-.100*B
sat=np.hypot(U,V); txt=Y>215
gx=np.abs(np.diff(Y,axis=2)); lap=np.abs(Y[:,:,2:]-2*Y[:,:,1:-1]+Y[:,:,:-2])
print(f"false colour on white {sat[txt].mean():5.2f}  edge energy (p99 grad) {np.percentile(gx,99):5.1f}  grain (median |lap|) {np.median(lap):4.2f}")
```

**Other techniques that worked:**
- **Offline FM experiments:** demodulate the int8 IQ in numpy (DC removal per 2^17 block, as `demod` does), then write a clean constant-amplitude IQ, `100·exp(j·cumsum(freq))`, for fpvrx to decode. That tests front-end ideas through fpvrx's own decoder without touching C.
- **Aligning two recordings:** decode both with `ffmpeg -vf fps=30,scale=160:120,format=gray`. Normalise each frame (crop the borders, zero mean, unit std), then pick the frame offset with the highest mean product. Check it per 2 s window for drift.
- **Lag:** `for i in 1 2 3 4 5 6; do cat dump.iq; done | FPVRX_TIMING=1 ./fpvrx --replay > /dev/null`. Any per-sample loop in `demod`, `decode_field`, `deinterlace` or `tnr_field` adds directly to lag. Keep inner loops branch-free and vectorisable; the channel filter holds 16 outputs in registers via gcc vector extensions.

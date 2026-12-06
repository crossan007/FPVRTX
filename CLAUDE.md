# fpvrx: notes for Claude

HackRF One analog-FPV receiver: 5.8 GHz FM, NTSC. The receiver is `fpvrx.c`; `display.c` is its native Wayland window. `fpv.sh` launches it with that window (or, `PLAYER=ffplay`, piped into ffplay). Read README.md for the user-facing view.

## Build and test

- `make` builds. It uses `-march=native`; the dev machine is a Xeon E5-2650 v2 (x86-64-v2, **no AVX2**).
- **Run `make test` after any change to fpvrx.c.** It's offline, deterministic and takes ~10 s once the synthetic signals are cached. All checks must pass.
- **Reference pictures:** a `WARN picture changed` means the decoded picture differs from `tests/ref/` (synthetic, in git) or `tests/data/ref/` (real captures, git-ignored).
  - If the change was intended, run `make test-ref` and say so.
  - If not, it's a regression.
- `make test K=<group>` runs a subset. `FPVRX_BIN=<path> python3 -I tests/run.py` tests another build, useful to prove a check catches a regression.
- **Test inputs:**
  - Real captures in `tests/data/` are git-ignored: `drone-good.iq` (strong), `drone-fading.iq` (fading). Raw dumps from `dumps/` can stand in.
  - Synthetic signals come from `gen_test.py` and `gen_latency.py` (seeded) and are cached in `tests/data/gen/`.
- The remaining compiler warning (`-Wformat-truncation` in `ui_row`) is known and harmless; the Makefile silences it.

## Hardware and environment facts

- **The user's drone transmits on R8, 5917 MHz** (NTSC camera, Betaflight OSD). Its VTX overheats on the bench and is usually **off**.
- **Before anything that needs the drone's signal, ask the user to turn the VTX on and wait for confirmation.** That covers `--scan`, `fpv.sh`, captures and live tests.
  - Receive-only HackRF smoke tests that don't need a signal (shutdown paths, AGC climbing on noise) are fine without asking.
- libhackrf has no `-dev` package here. Prototypes are declared at the top of fpvrx.c, and it links with `-l:libhackrf.so.0`.
- **Desktop is Wayland** (KWin 6.6, tearing allowed by default). ffplay needs `SDL_VIDEODRIVER=wayland` (GLX fails); fpv.sh handles this.
- The build needs wayland-client, wayland-egl, EGL, GLESv2 and xkbcommon (all present here); `make` generates the protocol code into `wl/` (git-ignored) with `wayland-scanner`.
- GPU is a GTX 980 Ti (NVENC H.264/H.265). If NVML reports a driver/library mismatch, NVENC fails until a reboot, and recording falls back to libx264. The same mismatch leaves new programs with Mesa's software EGL (llvmpipe); `--gl` then falls back to shared memory.
- The antenna must be connected through an **RP-SMA→SMA adapter**. Without it the signal is weak and fades badly. Check this first if reception looks bad.
- Interactive tests from a script need a pty: `script -qfc "<cmd>" /dev/null`, with keys piped in.

## Code map (fpvrx.c)

Pipeline: `rx_cb` → ring buffer → `reader_thr` → `worker_thr`/`demod` ×4 → `sync_thr` → `decoder_thr` → `writer_thr` → window or stdout (and the `rec_thr` recorders). The decode passes, `tnr_*` and `deint_band` each split their work over a small thread pool (`par_for`, `--field-threads`, 4 by default).

**Slices.** A field flows through sync, decoder and writer a USB block's lines at a time: `sync_thr` publishes `field_t.avail` after each block (`publish_lines`), `decoder_thr` decodes rows as soon as the line below each is in (`ndec`), the writer runs noise reduction (`tnr_rows`, 3 rows behind) and deinterlacing (`deint_rows`, 1 behind) on them and shows the finished frame rows in the window (`SLICE_MIN` 32 rows; stdout and the recorders get whole frames). Rows are byte-identical to whole fields (`--no-slices`): nothing may depend on rows below or on the whole field. Noise thresholds come from the rows above (`nw_median`: a running histogram over `NWIN_CORE` 178 rows for coring, `NWIN_TNR` 32 for noise reduction, into the previous field near the top). Taking them from the previous field instead lagged fades: +13% grain and +49% sparkle on the weak dump. `FPVRX_SLICE_STEP=1` makes files go slice by slice (they're otherwise faster than real time and each field is complete before the writer looks); the `slices` tests compare it with `--no-slices`. Measured with `--replay`: a row is final ~9 ms after its line arrives, ~18 with whole frames.

| piece | role |
|---|---|
| `rx_cb` | libhackrf callback: copies into the 64 MB ring; feeds the fast level meter (`fa_*`) and the arrival-time log (`tq`, used for the `lag` stat) |
| `demod` | DC removal, channel filter (`chan_filter`, 31 taps; cutoff per block in `slot_t.chfc`), FM discriminator, video FIR, per 2^17-sample block (`BLK`: one libhackrf USB transfer, 6.55 ms) |
| `par_for` | per-field thread pool: runs a pass over fixed bands of lines (`NBAND`) on the pool threads and the caller. Results don't depend on thread timing: noise samples go into per-line slots and are gathered in line order, so the output is byte-identical with `--field-threads 0`. |
| `sync_thr` | sets the channel filter's cutoff from the measured deviation (sync tip / peak white + `CH_MARGIN`, at least `--chan-bw`, off above 8 MHz; widens at once, narrows only after the narrower cutoff has held ~2 s (`CH_HOLD`); a change applies from block `ch_seq`, which no worker has taken yet); h-sync tracker (both edges; outliers move the timing only when 4 agree; loop gain falls with timing noise), IRE levels, line resampling to 910 samples/line, vsync flywheel (accepts vsync only near line 255+ unless lock is lost) |
| `decoder_thr` | one thread, fields in order, in slices. NTSC colour from per-line burst phase; adaptive line comb (weights by brightness match of the lines above/below, `COMB_T` 24 IRE); the comb's recovered luma detail is cored against the noise of the rows above (`nw_median`); chroma low-pass/subtraction, colour killer. `--decoders` is ignored |
| `writer_thr` | per slice: `tnr_rows` (temporal noise reduction and sparkle repair: running average of the same-parity fields where still, sparkle replacement by the average where still or by the lines above/below where moving; `--tnr`, default 0.7), then `deint_rows` (motion-adaptive: weave where still, edge-directed interpolation where moving; threshold from the noise, past fields only), OSD (`draw_rx_osd`: top-left channel/bars/dBm, top-right clock = the field's USB arrival time on the wall clock, bottom stats table: one column per measurement via `stat_col`, name over value, drawn by `stat_band`, dropped from the end if they don't fit; `s` cycles receiver → + sync band (h-sync tracker state) → off; `draw_rec_ind`), scan/no-signal screens (`render_status`), recorder feed. The OSD's panels are translucent, so each slice draws it over a copy of the whole frame (`osd`) and takes only its own rows into `out` |
| `agc_thr` | 10 Hz on the ADC-side meter: deadband rms 10–115, cut on clipping, one-step raise near the floor up to a gain ceiling (`gmax`), amp off when out of cut range; also smooths the meter for the OSD |
| `ctl_thr` | 1 Hz: frequency centring (median of 3 clean readings), one-off LNA `gain_scan` (VGA trim held under the AGC's `GAIN_CEIL`; abandoned and retried, up to 4 tries, if the level is unsteady; a retry waits for 5 s of steady level), auto raw-IQ dumps (`-weak`: SNR collapse while sync is still found, up to 3; `-synclost`: sync lost or <50 fields/s for 2 s while SNR > 18 dB, up to 2, 30 s apart; each with a `.txt` of receiver state), per-setting SNR averages for the `b` filter A/B |
| `scan_channels` | startup survey (16 MHz windows, `ring_flush` on every retune), `video_check` of candidates; channels within 12 MHz of a stronger one count as the same transmitter; the winner is chosen by power |
| `rec_thr` ×2 | `RS[0]` clean, `RS[1]` stats; queue → ffmpeg child (own process group, fragmented MP4); encoder picked once by `rec_pick_encoder` |
| `key_thr` | raw tty keys via `read(2)`: r/s/b/d/q, and `[ ] { } c a` posted to `chan_thr` |
| `chan_thr` | channel/band stepping (`find_chan`, `retune` bumps `tune_gen` so `ctl_thr` starts afresh); `rescan_live`: pauses the reader (`rd_pause`), runs `scan_channels`, resumes; auto-rescan after 5 s without fields when `g_auto_rescan` (default off) |
| recording side files | `rec_side_open`/`close`: `<base>.log` gets every `logmsg` line while recording, `<base>.csv` a row per second from main's status loop; closed when the last encoder finishes |
| `dump_thr` | writes the rolling 2 s raw-IQ buffer (`dbuf`) |
| `--capture` | `cap_push` (reader, after `dbuf`) queues every block (`CAPN`, 32 MB); `cap_thr` writes them; blocks the queue can't take are counted (`cap_drop`), never waited for; `cap_close` logs how log times map to file positions |
| `display.c` | `--window`: toplevel + desync subsurface (`vid`) scaled by wp_viewporter, letterboxed 4:3; `disp_present` copies into one of 3 shm buffers and commits (no queue: the compositor shows the latest); wp_presentation feedback gives `delay` (commit -> on screen, the DISP stat); tearing-control async hint (KWin then shows frames mid-refresh when fullscreen: ~2 ms instead of 15-28); idle inhibitor. One event thread per window dispatches with `d->mx` held, and every surface request is made with it held. Keys go through `on_win_key` -> `key_pfd` -> `key_thr` -> `handle_key` (the flash window too, `on_flash_key`), so a window's own thread never closes itself. `--gl`: EGL/GLES2 on the toplevel, surface made with the first picture at the configured size; measured no faster than shm here (KWin still composites it) |
| latency test | `l` / `--latency`: to measure fullscreen, the flash window must be on another monitor: KWin tears only while nothing else on that output is damaged, so a flash on top keeps the video at the refresh (camera: ~61 ms fullscreen tearing with slices, ~71 without in the same session, the same at 100 Hz, goggles ~24, vs 82-91 at the refresh vs 94-96 windowed). `lat_flash_thr` shows a black/white LFSR sequence in a second native window (ffplay without Wayland) (`lat_seq`, 1/30 s per state); `writer_thr` pushes each field's block means (`lat_push`, before TNR) into a ring; `lat_thr` (1 Hz, nice 10) correlates every block with the sequence at each delay (`lat_eval`, template exposure-averaged over a field, rows timed by line), clusters the fits; the direct view is the earliest cluster of 3+ blocks plus everything within 5 ms of it (room light, exposure pumping), boxed where the swing is strongest; copies are the other clusters, by delay after it. Timing copies against the direct view's observed waveform instead was tried: biased ~1 ms on the synthetic signal, because the patch's rows sample only a few ms of each field. From files the sequence starts at t = 0 and fields are timed by count; `gen_latency.py` makes the synthetic test signal |

## Things that bit us (keep them fixed)

- **Log through `logmsg()`, not `fprintf(stderr, ...)`.** It prefixes the wall-clock time (`22:41:05.37 fpvrx: ...`, matching the OSD clock) and writes the line in one piece so threads can't interleave. Debug output (`field`, `T`) stays plain.

- **Never read stdin with stdio in a thread.** A thread blocked in `fgets` holds the stdin lock, and `exit()` then deadlocks (the "can't Ctrl-C back to the shell" bug). That's why main ends with `_exit` after `rec_shutdown()` and `tty_restore()`.
- **Flush the ring after every retune.** When the reader isn't running (during the scan), the ring keeps filling with samples from the old frequency.
- **Don't snap h-sync timing to a single noisy measurement.** That caused the "alternating lines shifted left/right" artifact on weak signals. The weak-signal tests cover it.
- **Don't choose scan winners by SNR.** An off-channel neighbour 8 MHz away can read higher.
- **Frequency tracking acts only on strong, consistent readings** (SNR > 20 dB, 3 readings within 150 kHz). At weaker signal the offset estimate is biased by noise and multipath and made it wander ±300 kHz on walks.
- **Picture filters were tuned against measurements, not by eye** (false colour on white OSD text, edge energy, grain; OSD shimmer and interline combing): see the comments at `COMB_T` and at `deint_begin`. Re-measure on drone-good and a weak dump before changing them.
- **The gain scan must not compare settings across a fade.** With the drone moving, the level swings 10–20 dB between measurements, so the SNR follows the fade, not the setting. `try_gain` marks a result `steady` only if the level held within 6 dB and sat within 6 dB of target.
- **Keep the decode passes and the deinterlacer fast: their time is the latency.** Each field waits for them before it goes out. The first comb version (11 ms/field, branches inside the per-pixel loops) plus deinterlacing (5.8 ms/frame) pushed `lag` from ~16 to ~30 ms. Inner loops are kept plain and branch-free over arrays (`C4`/`S4` tables instead of `c4[n & 3]`) so gcc vectorizes them (~2.7 ms/field and ~2.2 ms/frame on one core), and both are split over the `par_for` pool (~1 ms each). With 2^17-sample blocks the total `lag` is ~10 ms (it was ~19.5 with 2^18 blocks and no pool), ~11 with the channel filter (live runs read ~1 ms more). `demod` is latency too: the filter's first version, which stored the outputs after every tap, added 2.3 ms per block; with 16 outputs held in registers (gcc vector extensions) it adds ~1. Measure any change with `--replay` and `FPVRX_TIMING=1` (`perf` isn't permitted here), and check that `--field-threads 0` and `--no-slices` give the same bytes.
- **Device setters go through `hwmx`/`hw_closed`.** At quit, main closes the HackRF while `ctl_thr` may be mid gain scan; without the guard its next `apply_gain` hit a closed handle (seen as a gain-scan log line after "HackRF closed").
- **The AGC must not chase fades** beyond the gain ceiling (`GAIN_CEIL`), and neither may the gain scan's VGA trim (it once picked LNA 40 + VGA 30, past the ceiling, and clipped when the signal returned). Above it, the receiver's own noise dominates and extra gain only clips when the signal returns.
- **ffplay needs `-autoexit`,** or quitting fpvrx leaves the window and fpv.sh hanging.
- **Sample positions are absolute indices: do the arithmetic in double.** `(i - 1) + (a - thr) / (a - b)` with a `long` i and float a, b is a *float* sum in C. `find_edge` and `hunt` did that (Dec 2026): a float holds an index to 8 samples past 2^27 (6.7 s at 20 MS/s), 64 past 2^30. The tracker coasted ever more, the picture slid sideways and washed out over the first minute ("clean at first lock, bad later"), and from 54 s sync collapsed for good. Short dumps decode from sample 0, so they never showed it; it took a full-session `--capture`. The `150 s into a run` tests (`FPVRX_SAMPLE0`) cover it.
- **The vsync detector must not latch.** A run of more than 12 consecutive lines flagged as vsync is noise, not vsync: `sync_thr` drops it (`vrun`) and resets `in_v`. Reset the run counter on every unflagged line, or one long run suppresses every later vsync.
- **FM click suppression was tried and dropped** (Dec 2026): amplitude-weighted normalised convolution and neighbour repair made no visible difference on the weak walk dump. The speckle there is ordinary below-threshold FM noise. An unregularised version also blew up, because FIR(w) nears 0 with negative taps, and broke vsync. Measure the picture against a frame, not only a metric, before trying again.
- **Noise levels on the decoded picture come from the vertical Laplacian (between field lines), not the horizontal one.** The video filter correlates neighbouring pixels on a line, so a horizontal estimate reads far too low. `tnr_pn` first did that: its thresholds sat inside the noise and it added speckle.
- **A temporal filter must not trust its running average blindly.** `tnr_pc` replaces a pixel by the average only if the average fits the current lines above and below. Without that, wrong averages froze into speckle that never cleared.
- **The channel filter's width must follow the transmitter's deviation.** A fixed ±5.5 MHz suits the user's VTX (peak ~2.5 MHz) but wiped the colour off the ±6 MHz synthetic bars. And the unfiltered path carries the filter's 15-sample delay, so switching the filter on doesn't jump every line's timing (that failed the strong-signal jitter check). A tracking filter (a narrow band following the carrier) was tried offline and did no better than the fixed one.
- **Judge sparkle with isolated dots, and align frames by content.** The old metric (departure from the vertical median) counted picture edges and hid a halving of sparkle in bad frames. A filtered decode can keep frames that the unfiltered one drops in a fade, so index-aligned "worst frame" comparisons mislead.
- **Fonts are pre-stretched ×1.156 horizontally,** because the 740×480 frame is displayed at 4:3. Regenerate them with `gen_font.py` (font_xs / font_row / font_s / font_l).

## Debug aids

| aid | what it gives |
|---|---|
| `FPVRX_DEBUG=1` | field line counts and parity |
| `FPVRX_DEBUG=3` | per slice: rows decoded, rows final after noise reduction, frame rows final |
| `FPVRX_SLICE_STEP=1` | files: each block's slice goes through decoder and writer before the next (to test slicing; files otherwise run ahead) |
| `FPVRX_DEBUG=2` | per-line `T <time> <in_vsync>` |
| `FPVRX_OSD=1` | the OSD when decoding files (`=2`: with the sync band, also live) |
| `--latency` on a file | logs the flash copies' delays at the end (`lat  ref ... | A +35.0 ms ...`); with `FPVRX_OSD=1` the boxes show in snapshots. For a dump taken during a live test, `--lat-t0 <lat_t0 from its .txt>` (file mode times fields by sample position, `f->ts`) |
| `--snap FILE --snap-frame N` | saves a frame as PPM |
| `--null` | no video output |
| `--capture FILE` | live: every block of raw IQ for the whole run (40 MB/s), so a failure can be decoded again offline from the same samples. A 2 s dump starts the decoder fresh and can't show state built up before it |
| `FPVRX_SAMPLE0=N` | numbers the samples from N, as if that far into a run (precision bugs in absolute positions show only after minutes) |
| `--window --tee \| ffplay ...` | both displays from the same frames, for a camera A/B with the latency test (`PLAYER=both ./fpv.sh`) |
| `FPVRX_SHM=xrgb`, `FPVRX_GL=force` | window: skip the 3-byte shm format; use GL even on the software renderer |
| `--replay` | decodes a capture from stdin in real time through the live path (paced into the ring in 256 KiB chunks, like libhackrf's USB transfers), so the `lag` stat works offline. A 2 s capture is too short for a report: `for i in 1 2 3 4 5 6 7 8; do cat f.iq; done \| FPVRX_TIMING=1 ./fpvrx --replay > /dev/null` |
| `FPVRX_TIMING=1` | every 5 s, where each frame's lag goes (mean/max per stage: block fill, USB+ring, demod, in-order+sync, decode, deinterlace, OSD+rec, present/pipe). The stages time a field's last line; a `picture rows final` line gives the average row's wait from its line's arrival (the slices' gain). With the window, a `display:` line too: commit -> on screen, USB arrival -> on screen, replaced/dropped frames, size, shm/GPU, at the refresh or mid-refresh (tearing), composited or scanned out. Works live too: `FPVRX_TIMING=1 ./fpv.sh` |
| raw dumps | `dumps/*.iq`, int8 IQ at 20 MS/s; decode with `./fpvrx < file`. Name ends `-manual`, `-weak` or `-synclost` (older ones: `-auto`); the `.txt` beside it has gains, filter, rms, SNR, fields/s at capture |

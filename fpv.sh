#!/usr/bin/env bash
# Live analog FPV viewer: HackRF (channel scan + auto-tune) -> fpvrx (multi-core demod/decode) -> its own window
#
# usage: ./fpv.sh [freq_MHz] [fpvrx options...]
#   ./fpv.sh                      scan all analog channels, lock onto the best video, auto-tune
#   ./fpv.sh 5917                 skip the scan: start at 5917 MHz, auto-tune from there
#   ./fpv.sh scan --bands ABEFR   scan only the common bands
#   ./fpv.sh 5917 --mono          black and white
#   FIXED=1 LNA=40 VGA=22 ./fpv.sh 5917.2    no auto-tuning
#
# env: LNA (0-40, step 8)  VGA (0-62, step 2)  AMP (0/1)  -- starting gains
#      FIXED=1  disable auto frequency and gain
#      BBF (HackRF baseband filter in MHz, e.g. 15; default 20 at 20 MS/s)
#      RESCAN=1  rescan the channels when no video has arrived for 5 s (or press a)
#      VLINES (lines per field, 240)  WIDTH (samples per line shown, 740)
#      SCALE (window height in px, 720)   FULLSCREEN=1 (or press f in the window)
#      PLAYER native (default on Wayland: fpvrx's own window, the lowest lag) | ffplay (fpvrx | ffplay,
#             the old way) | both (the two side by side, from the same frames: run the latency test, l,
#             with both in the camera's view to compare them)
#      DUMPS (where raw-IQ snapshots go, ./dumps; ~84 MB each)
#      REC=1  record from the start (or press r in this terminal to start/stop)
#      RECS (where recordings go, ./recordings)   REC_CODEC auto|hevc|h264|x265|x264
#      REC_MODE both (default: a clean and a stats file) | clean (camera + Betaflight OSD) | stats (with the receiver overlays)
#
# keys, in this terminal or the video window: [ ] channel, { } band, c rescan, a auto-rescan on/off, r record on/off,
#   s stats (cycles: + sync, off), l latency test, b baseband filter 15/20 MHz (A/B), d save raw IQ,
#   f fullscreen (window; Esc leaves it), q quit
set -euo pipefail

ARG=${1:-scan}
shift || true
LNA=${LNA:-32}
VGA=${VGA:-30}
AMP=${AMP:-1}
VLINES=${VLINES:-240}
WIDTH=${WIDTH:-740}
SCALE=${SCALE:-720}

DIR=$(cd "$(dirname "$0")" && pwd)
FPVRX="$DIR/fpvrx"
DUMPS=${DUMPS:-$DIR/dumps}   # raw-IQ snapshots: press Enter in this terminal, or automatic on a quality drop
RECS=${RECS:-$DIR/recordings}
RECOPT=(--rec-dir "$RECS" --rec-codec "${REC_CODEC:-auto}" --rec-mode "${REC_MODE:-both}")
[[ "${REC:-0}" == 1 ]] && RECOPT+=(--record)
[[ -n "${BBF:-}" ]] && RECOPT+=(--bb-filter "$BBF")
[[ "${RESCAN:-0}" == 1 ]] && RECOPT+=(--auto-rescan)
[[ -x "$FPVRX" ]] || { echo "build first: make" >&2; exit 1; }

if [[ "$ARG" == scan ]]; then
  SRC=(--scan)
  TITLE="FPV analog (scan)"
else
  SRC=(--hackrf "$ARG")
  TITLE="FPV ${ARG} MHz"
fi
AUTO=()
[[ "${FIXED:-0}" == 1 ]] && AUTO=(--no-auto-freq --no-auto-gain)

H=$((2 * VLINES))
# display at 4:3 regardless of the sample grid (fpvrx's font is pre-stretched for the default 740x480)
SAR=$(awk -v w="$WIDTH" -v h="$H" 'BEGIN { printf "%.5f", (4 / 3) / (w / h) }')
WIN_W=$(awk -v s="$SCALE" 'BEGIN { printf "%d", s * 4 / 3 }')

PLAYER=${PLAYER:-$([[ -n "${WAYLAND_DISPLAY:-}" ]] && echo native || echo ffplay)}
WIN=(--window --win-height "$SCALE" --title "$TITLE")
[[ "${FULLSCREEN:-0}" == 1 ]] && WIN+=(--fullscreen)
RX=("$FPVRX" "${SRC[@]}" --lna "$LNA" --vga "$VGA" --amp "$AMP" "${AUTO[@]}"
    --vlines "$VLINES" --width "$WIDTH" --dump-dir "$DUMPS" "${RECOPT[@]}")

# SDL's OpenGL path fails under XWayland on this machine; use native Wayland when available
if [[ -n "${WAYLAND_DISPLAY:-}" ]]; then export SDL_VIDEODRIVER=${SDL_VIDEODRIVER:-wayland}; fi
ffplay_win() {
  ffplay -hide_banner -loglevel error \
      -f rawvideo -pixel_format rgb24 -video_size "${WIDTH}x${H}" -framerate 120 \
      -fflags nobuffer -flags low_delay -framedrop -sync ext -autoexit \
      -vf "setsar=sar=${SAR}" -x "$WIN_W" -y "$SCALE" \
      -window_title "$1" -i -
}

case "$PLAYER" in
  native) exec "${RX[@]}" "${WIN[@]}" "$@" ;;
  ffplay) "${RX[@]}" "$@" | ffplay_win "$TITLE" ;;
  both)   "${RX[@]}" "${WIN[@]}" --tee "$@" | ffplay_win "$TITLE (ffplay)" ;;
  *)      echo "PLAYER: native, ffplay or both" >&2; exit 1 ;;
esac

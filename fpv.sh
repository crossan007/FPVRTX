#!/usr/bin/env bash
# Live analog FPV viewer: HackRF (auto-tuned) -> fpvrx (multi-core demod/decode) -> ffplay
#
# usage: ./fpv.sh [freq_MHz] [fpvrx options...]
#   e.g. ./fpv.sh 5917                      start near 5917 MHz, auto-centre + auto-gain
#        ./fpv.sh 5917 --mono               black and white
#        FIXED=1 LNA=40 VGA=22 ./fpv.sh 5917.22   no auto-tuning
#
# env: LNA (0-40, step 8)  VGA (0-62, step 2)  AMP (0/1)  -- starting gains
#      FIXED=1  disable auto frequency and gain
#      VLINES (lines per field, 240)  WIDTH (samples per line shown, 740)
#      SCALE (window height in px, 720)
set -euo pipefail

FREQ_MHZ=${1:-5917.2}
shift || true
LNA=${LNA:-32}
VGA=${VGA:-30}
AMP=${AMP:-1}
VLINES=${VLINES:-240}
WIDTH=${WIDTH:-740}
SCALE=${SCALE:-720}

DIR=$(cd "$(dirname "$0")" && pwd)
FPVRX="$DIR/fpvrx"
[[ -x "$FPVRX" ]] || { echo "build first: gcc -O3 -march=native -ffast-math -pthread -o fpvrx fpvrx.c -lm -l:libhackrf.so.0" >&2; exit 1; }

AUTO=()
[[ "${FIXED:-0}" == 1 ]] && AUTO=(--no-auto-freq --no-auto-gain)

H=$((2 * VLINES))
# display at 4:3 regardless of the sample grid
SAR=$(awk -v w="$WIDTH" -v h="$H" 'BEGIN { printf "%.5f", (4 / 3) / (w / h) }')
WIN_W=$(awk -v s="$SCALE" 'BEGIN { printf "%d", s * 4 / 3 }')

# SDL's OpenGL path fails under XWayland on this machine; use native Wayland when available
if [[ -n "${WAYLAND_DISPLAY:-}" ]]; then export SDL_VIDEODRIVER=${SDL_VIDEODRIVER:-wayland}; fi

"$FPVRX" --hackrf "$FREQ_MHZ" --lna "$LNA" --vga "$VGA" --amp "$AMP" "${AUTO[@]}" \
         --vlines "$VLINES" --width "$WIDTH" "$@" \
  | ffplay -hide_banner -loglevel error \
      -f rawvideo -pixel_format rgb24 -video_size "${WIDTH}x${H}" -framerate 120 \
      -fflags nobuffer -flags low_delay -framedrop -sync ext \
      -vf "setsar=sar=${SAR}" -x "$WIN_W" -y "$SCALE" \
      -window_title "FPV ${FREQ_MHZ} MHz (auto-tune)" -i -

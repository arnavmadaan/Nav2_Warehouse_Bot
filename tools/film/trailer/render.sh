#!/usr/bin/env bash
# Render seconds A to B of the film in 2-second parts, several at once.
# usage: tools/film/trailer/render.sh A B [JOBS]     (from the project root, on the host)
set -euo pipefail
P=${PARTS:-media/footage/promo/parts}; mkdir -p "$P"
part() {
  distrobox enter nav2-amr -- python3 tools/film/trailer/cut.py raw "$1" "$2" 2>>"$3/errors.log" </dev/null |
    ffmpeg -loglevel error -y -f rawvideo -pix_fmt bgr24 -s 1920x1080 -r 60 -i - -vf scale=out_color_matrix=bt709:out_range=tv -c:v libx264 -preset veryfast -crf 9 \
      -pix_fmt yuv420p -colorspace bt709 -color_primaries bt709 -color_trc bt709 "$3/$(printf %05d "$1").mp4"
}
export -f part
for ((n = $1 * 60; n < $2 * 60; n += 120)); do echo "$n $((n + 120)) $P"; done | xargs -P "${3:-7}" -L1 bash -c 'part "$@"' _

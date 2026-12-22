#!/usr/bin/env bash
# Turn a folder of numbered frames into an MP4 for editing.
#   tools/film/encode.sh FRAME_DIR OUT.mp4 [frames_per_second] [speed_up]
# speed_up 2 plays twice as fast (drops frames, keeps 30 fps).
set -e
dir=$1 out=$2 fps=${3:-15} speed=${4:-1}
ffmpeg -loglevel error -y -framerate "$fps" -i "$dir/%05d.jpg" \
  -vf "setpts=PTS/$speed,fps=30,format=yuv420p" -c:v libx264 -crf 20 -preset slow \
  -movflags +faststart "$out"
echo "$out $(ffprobe -v error -show_entries format=duration -of csv=p=0 "$out") s"

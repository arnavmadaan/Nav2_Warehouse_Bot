#!/usr/bin/env bash
# One unbroken stretch of the music (no loops, no edits), ending where the song itself ends, set to YouTube loudness.
# usage: sound.sh IN.wav OUT.wav
set -euo pipefail
IN=$1 OUT=$2 START=136 LEN=142
CUT="atrim=start=$START:duration=$LEN,asetpts=PTS-STARTPTS,afade=t=in:d=0.6:curve=hsin,afade=t=out:st=139.5:d=2.5:curve=hsin"
GAIN=$(ffmpeg -hide_banner -i "$IN" -af "$CUT,ebur128" -f null - 2>&1 | awk '/Integrated/{f=1} f&&/I:/{print -14.0-$2; exit}')
ffmpeg -hide_banner -loglevel error -y -i "$IN" -af "$CUT,volume=${GAIN}dB,alimiter=limit=0.84:attack=5:release=120:level=false" -ar 48000 -c:a pcm_s24le "$OUT"
ffmpeg -hide_banner -i "$OUT" -af ebur128=peak=true -f null - 2>&1 | tail -14 | grep -E "I:|LRA:|Peak:"

#!/bin/bash
# H.264 of the rendered images (S2) again, with the quality compared frame by
# frame (setpts=N on both sides: the psnr/ssim filters otherwise pair frames by
# their timestamps). Same encoder settings as run_experiments.py s2().
#
#   analysis/h264.sh OUT_DIR VIDEO.mkv...     (runs in r3v-experiments:humble)
set -euo pipefail
out=$(realpath "$1")
shift
mkdir -p "${out}"
mounts=(-v "${out}:/out")
args=()
for video in "$@"; do
  video=$(realpath "${video}")
  # <result dir>/S1/<run>/image.mkv or a copy named <machine>-<run>.mkv
  name=$(basename "${video}" .mkv)
  [ "${name}" = image ] && name=$(basename "$(dirname "${video}")")
  mounts+=(-v "${video}:/in/${name}.mkv:ro")
  args+=("${name}")
done
docker run --rm "${mounts[@]}" r3v-experiments:humble bash -c '
set -e
for name in '"${args[*]}"'; do
  dir=/out/${name}
  mkdir -p "${dir}"
  in=/in/${name}.mkv
  for enc in "crf18 -crf 18" "crf23 -crf 23" "crf28 -crf 28" \
             "cbr1600k -b:v 1600k -maxrate 1600k -bufsize 800k"; do
    set -- ${enc}
    label=$1; shift
    [ -f "${dir}/${label}-ssim.log" ] && continue
    ffmpeg -loglevel error -y -i "${in}" -c:v libx264 -preset veryfast -tune zerolatency \
      -pix_fmt yuv420p "$@" "${dir}/${label}.mp4"
    ffmpeg -loglevel error -i "${dir}/${label}.mp4" -i "${in}" -filter_complex \
      "[0:v]setpts=N/15/TB,split[a][c];[1:v]setpts=N/15/TB,split[b][d];[a][b]psnr=stats_file=${dir}/${label}-psnr.log;[c][d]ssim=stats_file=${dir}/${label}-ssim.log" \
      -f null -
  done
  stat -c "%n %s" "${dir}"/*.mp4 "${in}" > "${dir}/sizes.txt"
  ffprobe -v error -count_frames -select_streams v -show_entries stream=nb_read_frames \
    -of csv=p=0 "${in}" > "${dir}/frames.txt"
done
chown -R '"$(id -u):$(id -g)"' /out
'

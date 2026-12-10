#!/bin/bash
# Downloads the PBACalib sample data (authors' Google Drive folder
# 15Ev3qeRZoKknBvDcjrhP_d7PFisJME6W) file by file with gdown into $1.
# Only real/scene2 (img_un, pcd, models) and simu/noise-0.01, noise-0.02.
dst=${1:-/data}; list=$(dirname "$0")/data_files.txt; fail=0
while read id path; do
  [ -s "$dst/$path" ] && continue
  mkdir -p "$dst/$(dirname "$path")"
  gdown -q --retries 3 "https://drive.google.com/uc?id=$id" -O "$dst/$path" || { echo "FAILED $path"; fail=$((fail+1)); }
done < "$list"
echo "[fetch] done, $fail failures"

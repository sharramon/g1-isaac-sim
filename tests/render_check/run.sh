#!/usr/bin/env bash
# Render a saved map with the Quest page's mesh renderer in headless Chromium (WebGL2 on Mesa's CPU renderer),
# print the result line and save screenshots. Needs Docker and network access for apk once per run.
#   tests/render_check/run.sh MAP_FILE OUT_DIR
set -euo pipefail
repo="$(cd "$(dirname "$0")/../.." && pwd)"
map="$(realpath "$1")"; out="$(realpath "$2")"
docker run --rm -v "$repo":/w:ro -v "$(dirname "$map")":/m:ro -v "$out":/o node:20-alpine sh -c "
  apk add --no-cache chromium mesa-dri-gallium mesa-egl mesa-gles >/dev/null 2>&1
  flags='--headless=new --no-sandbox --use-gl=angle --use-angle=gl-egl --ignore-gpu-blocklist --allow-file-access-from-files --window-size=1600,830 --virtual-time-budget=20000'
  for style in fill edges; do
    url=\"file:///w/tests/render_check/index.html?map=file:///m/$(basename "$map")&style=\$style&pitch=25\"
    chromium-browser \$flags --dump-dom \"\$url\" 2>/dev/null | grep 'id=.out.' | sed \"s/<[^>]*>//g; s/^/\$style: /\"
    chromium-browser \$flags --screenshot=/o/render_\$style.png \"\$url\" >/dev/null 2>&1
  done
  ls /o"

#!/usr/bin/env bash
# Assemble the static operator site (GitHub Pages) from operator_site/ + the shared files in static/.
# usage: bash tools/build_site.sh <out_dir>     (the repo uses docs/)
set -e
HERE=$(cd "$(dirname "$0")/.." && pwd); OUT=${1:?out dir}
mkdir -p "$OUT/vosk"
cp "$HERE"/operator_site/{index.html,operator.js,wifiview.js,sw.js,manifest.webmanifest,icon.svg} "$OUT/"
cp "$HERE"/static/{style.css,stt.js} "$OUT/"
# the offline voice model (41 MB) is kept once, in the site folder; copy it only if this checkout has it
if [ -f "$HERE/static/vosk/model.tar.gz" ]; then cp "$HERE"/static/vosk/{vosk.js,model.tar.gz,README.txt} "$OUT/vosk/"; fi
[ -f "$OUT/vosk/model.tar.gz" ] || echo "WARNING: $OUT/vosk/model.tar.gz missing (see static/vosk/README.txt)"
touch "$OUT/.nojekyll"
echo "site in $OUT"

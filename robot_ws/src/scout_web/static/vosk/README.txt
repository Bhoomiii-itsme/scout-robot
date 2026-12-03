Offline speech-to-text for the browser (runs on the operator's device, never on the Jetson).

vosk.js         vosk-browser 0.0.8 (Apache-2.0), npm package dist/vosk.js
                https://github.com/ccoreilly/vosk-browser
                sha256 of the npm tarball: fd16fc7e64c935d7a79cf07c8f67d84232b6485376a59144af8a234979a9a4b4
model.tar.gz    vosk-model-small-en-us-0.15 (Apache-2.0) from https://alphacephei.com/vosk/models,
                re-packed from .zip to .tar.gz (vosk-browser loads gzipped tar archives)
                sha256 of the original zip: 30f26242c4eb449f948e42cb302dd7a686cb29a3423a8367f99ff41780942498

To use another language/model: download it from alphacephei.com/vosk/models, unzip, then
  tar -czf model.tar.gz <model-folder>

In the git repository these two files live only in docs/vosk/ (the operator site). The robot's own
page needs them only with operator_panels:=true; then copy them here and rebuild scout_web:
  cp docs/vosk/vosk.js docs/vosk/model.tar.gz robot_ws/src/scout_web/static/vosk/

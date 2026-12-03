#!/usr/bin/env bash
# CONTAINER: self-signed certificate so browsers allow the microphone on the robot page (https).
# Only needed if web_console runs with operator_panels:=true. The map/depth test view works on plain http.
# usage: bash make_cert.sh [out_dir] [extra IPs...]
OUT=${1:-/workspace/web_certs}; shift || true
mkdir -p "$OUT"
SAN="IP:192.168.55.1,IP:10.42.0.1,IP:127.0.0.1,DNS:localhost,DNS:scout.local"
for ip in "$@"; do SAN="$SAN,IP:$ip"; done
openssl req -x509 -newkey rsa:2048 -nodes -days 825 -subj "/CN=scout-robot" \
  -addext "subjectAltName=$SAN" -keyout "$OUT/scout.key" -out "$OUT/scout.crt" 2>/dev/null
chmod 600 "$OUT/scout.key"
echo "certificate: $OUT/scout.crt ($SAN)"

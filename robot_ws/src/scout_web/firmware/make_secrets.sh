#!/usr/bin/env bash
# Makes scout_espnow_bridge/secrets.h with fresh random ESP-NOW keys (git-ignored) and a backup in
# ~/scout_secrets/espnow_secrets.h. The values are never printed. Refuses to overwrite an existing secrets.h.
set -euo pipefail
dir="$(cd "$(dirname "$0")" && pwd)/scout_espnow_bridge"
out="$dir/secrets.h"
[ -e "$out" ] && { echo "secrets.h already exists, not overwriting: $out"; exit 1; }
umask 077
python3 -I - "$out" <<'EOF'
import secrets, string, sys
an = string.ascii_letters + string.digits
lo = string.ascii_lowercase + string.digits
r = lambda a, n: "".join(secrets.choice(a) for _ in range(n))
with open(sys.argv[1], "w") as f:
    f.write("// Real ESP-NOW keys. Git-ignored: never commit. Same file on both bridge boards.\n#pragma once\n")
    f.write('#define SCOUT_PAIR_KEY "scout-%s"\n' % r(lo, 12))
    f.write('#define SCOUT_PMK      "%s"\n' % r(an, 16))
    f.write('#define SCOUT_LMK      "%s"\n' % r(an, 16))
EOF
chmod 600 "$out"
mkdir -p "$HOME/scout_secrets" && chmod 700 "$HOME/scout_secrets"
cp "$out" "$HOME/scout_secrets/espnow_secrets.h" && chmod 600 "$HOME/scout_secrets/espnow_secrets.h"
echo "Wrote $out and backup $HOME/scout_secrets/espnow_secrets.h (values not shown)."

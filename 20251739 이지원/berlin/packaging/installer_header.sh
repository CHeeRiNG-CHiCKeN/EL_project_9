#!/usr/bin/env bash
# Self-contained installer for the provided misys:forza_full image.
set -euo pipefail
[[ -d /home/misys/forza_ws/race_stack/install ]] || { echo 'Use the provided misys:forza_full container.' >&2; exit 1; }
install_stage="$(mktemp -d /tmp/forza-final-install.XXXXXX)"
awk '/^__PAYLOAD_BELOW__$/ {body=1;next} body {print}' "$0" | base64 -d | tar -xz -C "$install_stage"
exec python3 "$install_stage/install_final_demo.py"
exit 1
__PAYLOAD_BELOW__

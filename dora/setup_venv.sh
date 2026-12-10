#!/usr/bin/env bash
# Build (or refresh) the obsbot-net service venv: exactly the lock's versions of the package's [dora]
# extra, plus the package itself as an editable install of THIS checkout (so main's code runs live,
# as the RobotDx plugin's does). Idempotent: run it again after a lock change.
#   /home/bam/driver_obsbot/dora/setup_venv.sh
# WHY driver-obsbot-venv, not bam_ws's ~/.local/share/obsbot-net/venv (2026-12-10): the live obsbot-dataflow.service
# runs bam_ws's package from that venv; building this one there would swap the live node's code underneath it.
# Point OBSBOT_NET_VENV at the live venv only when moving the service to this package.
# WHY its own venv: the package's .venv is the developers' (uv sync there removes extras it was not
# asked for), and the always-on node must not lose dora-rs to someone's test run.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(dirname "$HERE")"
VENV="${OBSBOT_NET_VENV:-$HOME/.local/share/obsbot-net/driver-obsbot-venv}"
unset VIRTUAL_ENV
uv venv --quiet --allow-existing --python 3.11 "$VENV"
uv export --project "$PKG" --frozen --extra dora --no-hashes --no-emit-project --no-header \
  --quiet > "$VENV/requirements.txt"
uv pip install --quiet --python "$VENV/bin/python" -r "$VENV/requirements.txt"
uv pip install --quiet --python "$VENV/bin/python" --no-deps -e "$PKG"
"$VENV/bin/python" -c "import dora, pyarrow, cv2, numpy, driver_obsbot.dora_node; print('obsbot-net venv ok:', '$VENV')"

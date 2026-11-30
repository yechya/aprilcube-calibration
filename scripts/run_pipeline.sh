#!/usr/bin/env sh
# Only installs this checkout into its local venv and runs the offline CLI.
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
venv="$root/.venv"
if [ "$#" -eq 0 ]; then
    printf '%s\n' 'Usage: scripts/run_pipeline.sh demo --output DIR' \
        '       scripts/run_pipeline.sh pipeline --config SESSION.json --output DIR' >&2
    exit 2
fi
case "$1" in demo|pipeline) ;; *) printf '%s\n' 'Expected demo or pipeline' >&2; exit 2 ;; esac
if [ ! -x "$venv/bin/python" ]; then
    "${PYTHON:-python3.12}" -m venv "$venv"
fi
"$venv/bin/python" -m pip install "$root"
exec "$venv/bin/aprilcube-calibration" "$@"

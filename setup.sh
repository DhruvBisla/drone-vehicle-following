#!/bin/sh
# Reproducible local environment; no changes to the system Python.
set -eu
cd "$(dirname "$0")"
export UV_CACHE_DIR="$PWD/.cache/uv"
export UV_PYTHON_INSTALL_DIR="$PWD/.python"
uv python install --no-bin 3.12
uv sync --locked
printf '\nReady. Run .venv/bin/python scripts/smoke_test.py --headless\n'

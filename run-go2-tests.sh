#!/usr/bin/env bash
set -eo pipefail
export PYTHONPATH="$HOME/.cache/pivot-go2-reality-deps:${PYTHONPATH:-}"
export PATH="$HOME/.cache/pivot-go2-reality-deps/bin:$PATH"
cd -- "$(dirname -- "$0")"
exec /usr/bin/python3 -m pytest -q testing "$@"
#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
mode="${1:-direct}"
if [[ "$mode" != direct && "$mode" != planner ]]; then
    printf 'Usage: %s [direct|planner] [additional server options]\n' "$0" >&2
    exit 2
fi
if (( $# )); then shift; fi
http_port="${GO2_HTTP_PORT:-8769}"
if [[ "$mode" == planner ]]; then
    api_port="${GO2_API_PORT:-65443}"
else
    api_port="${GO2_API_PORT:-65442}"
fi
pids=()
cleanup() {
    if (( ${#pids[@]} )); then
        kill "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

cd "$root"
if [[ "$mode" == planner ]]; then
    bash run-go2-planner.sh &
    pids+=("$!")
fi
python3 -m http.server "$http_port" --bind 127.0.0.1 --directory "$root" &
pids+=("$!")
bash run-go2-preview.sh "$mode" "$api_port" physics "$@" &
pids+=("$!")
printf 'Open Robot Room at http://127.0.0.1:%s/dashboard/?simulation=1&port=%s\n' "$http_port" "$api_port"
wait -n

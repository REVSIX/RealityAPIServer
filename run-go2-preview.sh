#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$HOME/.cache/pivot-go2-reality-deps:${PYTHONPATH:-}"
mode="${1:-direct}"
port="${2:-65442}"
backend="${3:-kinematic}"
if (( $# >= 3 )); then shift 3; else set --; fi
if [[ "$backend" == physics ]]; then
    export PYTHONPATH="$PYTHONPATH:$HOME/.cache/pivot-go2-physics-deps"
fi
domain=77
if [[ "$mode" == planner ]]; then domain=78; fi
export ROS_DOMAIN_ID="${PIVOT_GO2_DOMAIN:-$domain}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
cd -- "$(dirname -- "$0")"
exec /usr/bin/python3 server.py --go2-sim "$mode" --port "$port" --go2-backend "$backend" "$@"

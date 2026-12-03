#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$HOME/.cache/pivot-go2-reality-deps:${PYTHONPATH:-}"
mode="${1:-direct}"
domain=77
if [[ "$mode" == planner ]]; then domain=78; fi
export ROS_DOMAIN_ID="${PIVOT_GO2_DOMAIN:-$domain}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
cd -- "$(dirname -- "$0")"
exec /usr/bin/python3 server.py --go2-sim "$mode" --port "${2:-65442}"
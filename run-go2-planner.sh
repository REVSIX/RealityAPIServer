#!/usr/bin/env bash
set -eo pipefail
export PATH=/usr/local/bin:/usr/bin:/bin
source /opt/ros/jazzy/setup.bash
work="${PIVOT_GO2_PLANNER_WS:-$HOME/pivot-go2-linux}"
source "$work/install/local_setup.bash"
deps="${PIVOT_GO2_PLANNER_DEPS:-$work/deps/opt/ros/jazzy}"
export LD_LIBRARY_PATH="$deps/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID="${PIVOT_GO2_DOMAIN:-78}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
exec ros2 launch local_planner local_planner.launch autonomyMode:=true is_real_robot:=false     maxSpeed:=0.6 autonomySpeed:=0.5 goalX:=1.0 goalY:=14.0
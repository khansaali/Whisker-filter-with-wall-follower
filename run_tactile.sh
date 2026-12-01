#!/bin/bash
# Usage: bash run_tactile.sh LENGTH COUNT SPEED      e.g. bash run_tactile.sh 1.5 9 1.0 (final result)
# Starts the loggers, the whisker filter and the wall follower together. Ctrl+C stops everything.
if [ $# -ne 3 ]; then
    echo "usage: bash run_tactile.sh LENGTH COUNT SPEED"
    exit 1
fi
# refuse to start if nodes from an earlier run are still alive (two nodes would both drive the car)
if pgrep -f "lib/ftg_racer/" > /dev/null; then
    echo "Nodes from an earlier run are still running:"
    pgrep -fa "lib/ftg_racer/"
    echo "Stop them first with:  pkill -f lib/ftg_racer/"
    exit 1
fi

L=$1
N=$2
V=$3
LABEL="tact_wall_R${L}_N${N}_v${V}"

set -m    # job control: each node gets its own process group, so Ctrl+C can be passed on cleanly

ros2 run ftg_racer metrics_node --ros-args -p label:=$LABEL -p track:=levine &
P1=$!
ros2 run ftg_racer progress_logger --ros-args -p label:=$LABEL &
P2=$!
ros2 run ftg_racer whisker_filter --ros-args -p length:=$L -p count:=$N &
P3=$!
sleep 4    # let the loggers and the filter start before the car moves
echo ">>> starting the wall follower: $LABEL  (Ctrl+C to stop and save)"
ros2 run ftg_racer wall_follower --ros-args -p length:=$L -p speed:=$V &
P4=$!

# Ctrl+C: send SIGINT to each node's whole process group (the 'ros2 run' wrapper AND the node itself)
trap 'echo ">>> stopping..."; for P in $P4 $P3 $P2 $P1; do kill -INT -- -$P 2>/dev/null; done' INT
wait
wait    # second wait: after Ctrl+C, give every node time to save its results and exit
echo ">>> done: $LABEL"
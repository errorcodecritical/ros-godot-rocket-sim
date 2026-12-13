#!/usr/bin/env bash
# Dispersed mission campaign in Godot: pixi run campaign <name> [runs] [extra Godot user args]
#
# Starts the bridges and the flight software (on the state estimate, with the test hooks),
# runs Godot's MonteCarloRunner for <runs> sequential runs (default 50) of the reference
# mission with the default dispersions, stops ROS again. Resumable: running the same name
# again continues where it stopped. Results: recordings/montecarlo/<name>/runs.jsonl;
# summary: pixi run campaign-report <name>. GODOT=/path/to/godot to choose the binary.
#   e.g. pixi run campaign wind5 50 --mc-wind=5 --sim-speed=1.5 --main-view=0
set -u
cd "$(dirname "$0")/.."
name=${1:?usage: campaign.sh <name> [runs] [godot user args...]}
runs=${2:-50}
shift; [ $# -gt 0 ] && shift
GODOT=${GODOT:-godot}
mkdir -p "recordings/montecarlo/$name"
setsid bash ros/ws.sh ros2 launch rocket_bringup sim.launch.py > "recordings/montecarlo/$name/bridges.log" 2>&1 &
pg_sim=$!
setsid bash ros/ws.sh ros2 launch rocket_bringup mission.launch.py estimate:=true campaign:=true > "recordings/montecarlo/$name/fsw.log" 2>&1 &
pg_fsw=$!
sleep 4
"$GODOT" --path . -- --mc-name="$name" --mc-runs="$runs" --mc-quit "$@"
rc=$?
kill -INT -- -"$pg_fsw" -"$pg_sim" 2>/dev/null
sleep 3
kill -KILL -- -"$pg_fsw" -"$pg_sim" 2>/dev/null
echo "campaign $name done (exit $rc): recordings/montecarlo/$name/runs.jsonl"
exit $rc

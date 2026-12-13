#!/usr/bin/env bash
# Flight tests in Godot: pixi run test-sim [mission] [hop]   (default: both suites)
#
# For each suite: starts the bridges and the flight software (on the state estimate, with the
# test hooks), runs Godot with the suite (tests/flight/<suite>.json), stops ROS again.
# Godot judges every case from its ground truth; results in recordings/tests/<suite>-<time>/.
# Exit code 1 if any case failed. GODOT=/path/to/godot to choose the binary; extra Godot
# user arguments via GODOT_ARGS (e.g. GODOT_ARGS="--sim-speed=2 --render-fps=30").
set -u
cd "$(dirname "$0")/.."
GODOT=${GODOT:-godot}
# Cameras need a real renderer (--headless has none). Without a display, run Godot on a virtual
# X display (Mesa software OpenGL; slower, but the cameras render). Install: apt install xvfb
WRAP=()
if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    if command -v xvfb-run > /dev/null; then
        WRAP=(xvfb-run -a -s "-screen 0 1280x720x24")
        echo "no display: running Godot under xvfb-run (software rendering)"
    else
        echo "no display and no xvfb-run: the cameras cannot render (apt install xvfb)" >&2
    fi
fi
suites=("$@")
[ ${#suites[@]} -eq 0 ] && suites=(mission hop)
mkdir -p recordings/tests
rc=0
for suite in "${suites[@]}"; do
    case "$suite" in
        mission) launch=mission.launch.py ;;
        hop) launch=hop.launch.py ;;
        *) echo "unknown suite $suite (mission, hop)"; exit 2 ;;
    esac
    echo "=== flight tests: $suite"
    setsid bash ros/ws.sh ros2 launch rocket_bringup sim.launch.py > "recordings/tests/$suite-bridges.log" 2>&1 &
    pg_sim=$!
    setsid bash ros/ws.sh ros2 launch rocket_bringup "$launch" estimate:=true campaign:=true > "recordings/tests/$suite-fsw.log" 2>&1 &
    pg_fsw=$!
    sleep 4
    # shellcheck disable=SC2086
    "${WRAP[@]}" "$GODOT" --path . -- --test-suite="$suite" ${GODOT_ARGS:-} || rc=1
    kill -INT -- -"$pg_fsw" -"$pg_sim" 2>/dev/null
    sleep 3
    kill -KILL -- -"$pg_fsw" -"$pg_sim" 2>/dev/null
done
[ $rc -eq 0 ] && echo "all flight tests passed" || echo "flight tests FAILED (see recordings/tests/)"
exit $rc

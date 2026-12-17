#!/usr/bin/env bash
# Build only the CAD and inspection packages. Do not start the legacy controllers.
set -eo pipefail
cd "$(dirname "$0")"
if [[ "${1:-}" == "--replay" ]]; then
    exec bash demo.sh 9
fi
[[ -r /opt/ros/humble/setup.bash ]] || { echo "请先执行 bash install.sh" >&2; exit 1; }
export PATH=/usr/bin:/bin:/usr/sbin:/sbin:$PATH
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to wheelleg_nav
source install/setup.bash
export ROS_DOMAIN_ID=${LAB_DOMAIN:-61} ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
export GAZEBO_MASTER_URI="http://localhost:$((11400+ROS_DOMAIN_ID))"
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_PLUGIN_PATH="$PWD/install/wheelleg_nav/lib:${GAZEBO_PLUGIN_PATH:-}"
if [[ "${1:-}" == "--both" ]]; then
    shift
    folder="runs/pair-$(date +%Y%m%d-%H%M%S)"
    deck=(); port=()
    if [[ "$1" == --saved ]]; then
        shift
        deck=(--map-from maps/deck)
        port=(--map-from maps/port)
    fi
    status=0
    python3 src/wheelleg_nav/scripts/run.py --out "$folder/deck" "${deck[@]}" "$@" || status=$?
    if ((status == 130 || status == 143)); then exit "$status"; fi
    # Keep diagnostic replays when a completed run misses a check.
    if [[ "$status" != 0 && ! -s "$folder/deck/metrics.json" ]]; then exit "$status"; fi
    python3 src/wheelleg_nav/scripts/run.py --out "$folder/reef" --rough "${port[@]}" "$@" || status=$?
    if [[ -s "$folder/reef/metrics.json" ]]; then
        python3 src/wheelleg_nav/scripts/overview.py "$folder/deck" "$folder/reef"
        echo "本轮回放 $PWD/$folder/轮腿仿真入口.html"
    fi
    exit "$status"
fi
if [[ "${1:-}" == "--compare" ]]; then
    shift
    exec python3 src/wheelleg_nav/scripts/compare.py "$@"
fi
exec python3 src/wheelleg_nav/scripts/run.py "$@"

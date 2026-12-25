#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "$0")"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
if [[ "${1:-check}" == offline ]]; then
    exec python3 -B -m unittest -v test_task2 test_race test_lock test_stripe test_guide test_pair test_pace
fi
if [[ "${1:-check}" == view || "${1:-check}" == turnview ]]; then
    source /opt/ros/jazzy/setup.bash
    exec python3 -u -B preview.py "$@"
fi
if [[ ! -r /dev/i2c-1 || ! -w /dev/i2c-1 ]]; then
    if [[ "$(id -gn)" == i2c ]]; then
        echo "Cannot access /dev/i2c-1" >&2
        exit 1
    fi
    exec sudo -H -u "$(id -un)" -g i2c bash "$PWD/run.sh" "$@"
fi
if [[ "${1:-check}" == probe ]]; then
    exec python3 -u -B live.py "$@"
fi
source /opt/ros/jazzy/setup.bash
workspace_setup="${AUTONOMOUS_SETUP:-$PWD/../../install/setup.bash}"
if [[ ! -f "$workspace_setup" ]]; then
    workspace_setup="$HOME/autonomous_pi/autonomous_final_ws/install/setup.bash"
fi
if [[ ! -f "$workspace_setup" ]]; then
    echo "Build the ROS workspace first or set AUTONOMOUS_SETUP to its install/setup.bash." >&2
    exit 1
fi
source "$workspace_setup"
exec python3 -u -B live.py "$@"

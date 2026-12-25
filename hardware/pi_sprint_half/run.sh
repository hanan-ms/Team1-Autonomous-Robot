#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "$0")"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
if [[ "${1:-check}" == offline ]]; then
    exec python3 -B -m unittest -v test_live
fi
if [[ "${1:-check}" == view ]]; then
    source /opt/ros/jazzy/setup.bash
    exec python3 -u -B preview.py
fi
if [[ ! -r /dev/i2c-1 || ! -w /dev/i2c-1 ]]; then
    if [[ "$(id -gn)" == i2c ]]; then
        echo "Cannot access /dev/i2c-1" >&2
        exit 1
    fi
    exec sudo -H -u "$(id -un)" -g i2c bash "$PWD/run.sh" "$@"
fi
source /opt/ros/jazzy/setup.bash
source "$HOME/autonomous_pi/autonomous_final_ws/install/setup.bash"
exec python3 -u -B live.py "$@"

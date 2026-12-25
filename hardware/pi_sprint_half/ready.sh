#!/bin/bash
set -e
cd -- "$(dirname -- "$0")"
case "${1:-check}" in
    view) exec bash ./start.sh "$@" ;;
    check|finish|auto70|auto100) ;;
    *) exit 2 ;;
esac
if [[ ! -r /dev/i2c-1 || ! -w /dev/i2c-1 ]]; then
    if [[ "$(id -gn)" == i2c ]]; then
        echo 'Cannot access /dev/i2c-1. No start.' >&2
        exit 1
    fi
    exec sudo -H -u "$(id -un)" -g i2c bash "$PWD/ready.sh" "$@"
fi
exec bash ./start.sh "$@"

#!/usr/bin/env bash
set -euo pipefail

container=fd_runtime
runtime=/root/data/rtmdet-orin02
tty_flags=(-i)
if [[ -t 0 && -t 1 ]]; then tty_flags=(-it); fi

case "${1:-live}" in
    live)
        if [[ -n $(ss -H -ltn '( sport = :11321 or sport = :8766 )') ]]; then
            printf 'ROS port 11321 or Foxglove port 8766 is already in use.\n' >&2
            exit 1
        fi
        if [[ $(docker inspect -f '{{.State.Running}}' "$container") != true ]]; then
            docker start "$container" >/dev/null
        fi
        exec docker exec "${tty_flags[@]}" "$container" \
            flock -n --no-fork "$runtime/live.lock" bash "$runtime/app/orin02_live.sh" \
            "$runtime/model" "${RTMDET_FOXGLOVE_ADDRESS:-127.0.0.1}"
        ;;
    record)
        exec docker exec "${tty_flags[@]}" "$container" bash "$runtime/app/record_annotated.sh"
        ;;
    *)
        printf 'Usage: %s [live|record]\n' "$0" >&2
        exit 2
        ;;
esac

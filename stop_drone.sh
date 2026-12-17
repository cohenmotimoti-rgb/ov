#!/usr/bin/env bash
# Stop everything fly_drone.py runs: fly_drone.py itself, PX4 (and its helper
# processes), MediaMTX and ffmpeg (camera streaming). Also removes PX4's lock
# and socket files, so the next run can start PX4 instance 0 again.
#
# Use it when a run crashed or was killed and left processes behind (symptoms:
# QGroundControl shows the drone as disconnected, "[px4] <defunct>" in ps).
#
# Inside the container:   /isaac-sim/ov/stop_drone.sh [-n]
# On the host:            ~/ov/stop_drone.sh [-n]     (runs itself in the isaac-sim container)
#   -n   dry run: only show what would be stopped
set -u

CONTAINER=isaac-sim
DRY=0
[ "${1:-}" = "-n" ] && DRY=1

# On the host: run this same script inside the container.
if [ ! -d /isaac-sim ]; then
    if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
        echo "container '$CONTAINER' isn't running: nothing to stop"
        exit 0
    fi
    exec docker exec -i "$CONTAINER" bash -s -- "$@" < "$0"
fi

# Process groups, stopped in this order. fly_drone.py first: when it exits
# normally it stops its own PX4/MediaMTX/ffmpeg, and the later groups catch
# whatever it left behind.
NAMES=("fly_drone.py" "PX4" "MediaMTX" "ffmpeg (stream)")
# Matched against the whole command line, anchored at the program that runs, so an
# editor or shell that merely mentions fly_drone.py isn't touched.
PATTERNS=(
    "^(/bin/bash )?[^ ]*(python3[.0-9]*|python\.sh) ([^ ]+ )*[^ ]*fly_drone\.py( |$)"
    "^/opt/PX4-Autopilot/build/px4_sitl_default/bin/px4( |$)|^(sh -c -- )?/bin/sh /opt/PX4-Autopilot/ROMFS/px4fmu_common/init\.d-posix/rcS|^px4-[a-z0-9_]+( |$)"
    "^/opt/mediamtx/mediamtx( |$)"
    "^ffmpeg .*-f rawvideo .*-f rtsp"
)
WAIT=(10 5 5 5)   # seconds to wait after SIGTERM before SIGKILL

# never this script, and never PID 1 (the container's main shell)
pids_of() { pgrep -f -- "$1" | grep -vxE "$$|1" || true; }

show() {
    local pids
    pids=$(echo $1)
    [ -n "$pids" ] && ps -o pid=,etime=,args= -p "${pids// /,}" | cut -c1-110 | sed 's/^/    /'
}

found=0
for i in "${!NAMES[@]}"; do
    pids=$(pids_of "${PATTERNS[$i]}")
    [ -z "$pids" ] && continue
    found=1
    echo "${NAMES[$i]}:"
    show "$pids"
    [ $DRY = 1 ] && continue

    kill -TERM $pids 2>/dev/null
    for _ in $(seq $((WAIT[$i] * 10))); do
        [ -z "$(pids_of "${PATTERNS[$i]}")" ] && break
        sleep 0.1
    done
    left=$(pids_of "${PATTERNS[$i]}")
    if [ -n "$left" ]; then
        echo "    still running after ${WAIT[$i]} s, killing: $(echo $left)"
        kill -KILL $left 2>/dev/null
        sleep 0.5
    fi
done

files=$(ls /tmp/px4_lock-* /tmp/px4-sock-* 2>/dev/null)
if [ -n "$files" ]; then
    found=1
    echo "PX4 lock/socket files:"
    echo "$files" | sed 's/^/    /'
    [ $DRY = 0 ] && rm -f $files
fi

if [ $found = 0 ]; then
    echo "nothing running: fly_drone.py, PX4, MediaMTX and the stream are all stopped"
    exit 0
fi

if [ $DRY = 1 ]; then
    echo "(dry run: nothing stopped)"
    exit 0
fi

# Check
remaining=""
for p in "${PATTERNS[@]}"; do remaining+=" $(pids_of "$p")"; done
remaining=$(echo $remaining)
if [ -n "$remaining" ]; then
    echo "WARNING: still running:"
    show "$remaining"
    exit 1
fi
echo "all stopped."
# Zombies ("<defunct>") can remain: they use no resources, and they disappear
# when the container exits.

#!/usr/bin/env bash
# Fly over Paris with the Environments-window sky (paris-dynamic.usd), the suggested way:
# no Isaac Sim window, drone camera looking down, streamed over RTSP (watch it in QGroundControl,
# ffplay or VLC at rtsp://localhost:8554/camera_stream). See QuickStart.md section 4.
#
# Inside the container, from /isaac-sim (where ./run.bash lands you):  ./start_paris.bash
# From the host: ~/docker_5.1/paris.bash
# Extra options go to fly_drone.py, e.g.  ./start_paris.bash --stream_res 640x360 --stream_fps 15
# They override the defaults below (e.g. --stream_url, --cam_rpy, --geo), except --headless.
exec /isaac-sim/python.sh /isaac-sim/ov/fly_drone.py \
    --usd /isaac-sim/ov/paris-dynamic.usd \
    --cam_rpy 0 90 0 \
    --stream_url rtsp://localhost:8554/camera_stream \
    --headless \
    "$@"

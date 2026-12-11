#!/usr/bin/env bash
set -euo pipefail

service_dir=/opt/apps/roboticsservice
(
    cd "$service_dir"
    export LD_LIBRARY_PATH="$service_dir:$service_dir/lib:$service_dir/SDK/x64"
    export QT_PLUGIN_PATH="$service_dir/plugins"
    export QT_QML_PATH="$service_dir/qml"
    exec ./RoboticsServiceProcess
) &
service_pid=$!
relay_pid=""

cleanup() {
    kill "$service_pid" 2>/dev/null || true
    if [[ -n "$relay_pid" ]]; then
        kill -INT "$relay_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

sleep 1
if ! kill -0 "$service_pid" 2>/dev/null; then
    wait "$service_pid"
    exit 1
fi
python3 -u /app/pico_live_streaming.py "$@" &
relay_pid=$!
wait -n "$service_pid" "$relay_pid"

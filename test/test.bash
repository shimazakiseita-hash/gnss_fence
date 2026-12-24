#!/bin/bash
# SPDX-FileCopyrightText: 2026 Seita Shimazaki
# SPDX-License-Identifier: BSD-3-Clause

ng() {
    echo "${1}行目が違うよ"
    res=1
}

res=0
export PYTHONUNBUFFERED=1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash || exit 1
cd "${1:-$HOME}/ros2_ws" || exit 1
colcon build --packages-select gnss_fence || exit 1
source install/setup.bash || exit 1

logs=$(mktemp -d) || exit 1
groups=()

# プロセスグループの終了を期限付きで待つ。
wait_group() {
    local pid=$1 deadline=$((SECONDS + $2))
    while kill -0 -- "-$pid" 2>/dev/null; do
        (( SECONDS >= deadline )) && return 1
        sleep 0.1
    done
}

stop_group() {
    kill -INT -- "-$1" 2>/dev/null
    wait_group "$1" 5 || kill -KILL -- "-$1" 2>/dev/null
    wait "$1" 2>/dev/null
}

cleanup() {
    local pid
    for pid in "${groups[@]}"; do
        stop_group "$pid"
    done
    rm -rf "$logs"
}
trap cleanup EXIT
trap 'exit 1' INT TERM

if ! colcon test --packages-select gnss_fence --return-code-on-test-failure; then
    ng "$LINENO"
    colcon test-result --test-result-base build/gnss_fence --verbose
fi

env --default-signal=INT setsid ros2 run gnss_fence fence_monitor --ros-args \
    -p 'polygon:=[35.0,140.0,35.0,140.0011,35.0009,140.0011,35.0009,140.0]' \
    >"$logs/node" 2>&1 &
node=$!
groups+=("$node")

check_case() {
    local line=$1 lat=$2 lon=$3 v=$4 state=$5 margin=$6
    local sender state_reader margin_reader
    env --default-signal=INT setsid ros2 topic pub -r 10 /fix sensor_msgs/msg/NavSatFix \
        "{status: {status: 0}, latitude: $lat, longitude: $lon,
        position_covariance: [$v,0,0,0,$v,0,0,0,$v], position_covariance_type: 2}" \
        >"$logs/pub" 2>&1 &
    sender=$!
    groups+=("$sender")
    env --default-signal=INT setsid timeout -k 2 20 ros2 topic echo --once --no-daemon \
        --field data /fence/state std_msgs/msg/String >"$logs/state" 2>"$logs/state.err" &
    state_reader=$!
    groups+=("$state_reader")
    env --default-signal=INT setsid timeout -k 2 20 ros2 topic echo --once --no-daemon \
        --field data /fence/margin std_msgs/msg/Float64 >"$logs/margin" 2>"$logs/margin.err" &
    margin_reader=$!
    groups+=("$margin_reader")
    wait "$state_reader" || ng "$line"
    wait "$margin_reader" || ng "$line"
    [ "$(sed '/^---$/d' "$logs/state")" = "$state" ] || ng "$line"
    awk -v expected="$margin" '
        NF && $0 != "---" {
            count++; delta = $1 - expected
            if (delta < 0) delta = -delta
            ok = (delta <= 0.05)
        }
        END { exit !(count == 1 && ok) }
    ' "$logs/margin" || ng "$line"
    stop_group "$sender"
}

check_case "$LINENO" 35.00045 140.00055 1 inside 49.92
check_case "$LINENO" 35.00045 140.00055 900 uncertain 49.92
check_case "$LINENO" 35.00045 140.0020 1 outside -82.16
check_case "$LINENO" 35.00045 140.00002 4 uncertain 1.83

kill -INT -- "-$node" 2>/dev/null || ng "$LINENO"
if ! wait_group "$node" 10; then
    ng "$LINENO"
    kill -KILL -- "-$node" 2>/dev/null
fi
wait "$node" || ng "$LINENO"
if grep -q Traceback "$logs/node"; then
    ng "$LINENO"
fi
if [ "$res" != 0 ]; then
    cat "$logs"/*
fi
[ "${res}" = 0 ] && echo OK
exit $res

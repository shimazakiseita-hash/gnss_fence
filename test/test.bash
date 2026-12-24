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

check_no_traceback() {
    if grep -q Traceback "$logs/node"; then
        ng "$1"
    fi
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

polygon='polygon:=[35.0,140.0,35.0,140.0011,35.0009,140.0011,35.0009,140.0]'

check_invalid() {
    local line=$1 reason=$2 status
    shift 2
    timeout 10 ros2 run gnss_fence fence_monitor --ros-args "$@" \
        >"$logs/invalid.out" 2>"$logs/invalid.err"
    status=$?
    [ "$status" = 1 ] || ng "$line"
    grep -q "$reason" "$logs/invalid.err" || ng "$line"
    if grep -q Traceback "$logs/invalid.err"; then
        ng "$line"
    fi
}

check_invalid "$LINENO" required
check_invalid "$LINENO" pairs -p 'polygon:=[0.0,0.0,1.0]'
check_invalid "$LINENO" three -p 'polygon:=[0.0,0.0,1.0,1.0]'
check_invalid "$LINENO" range -p 'polygon:=[91.0,0.0,0.0,1.0,1.0,0.0]'
check_invalid "$LINENO" same -p 'polygon:=[0.0,0.0,0.0,0.0,1.0,1.0]'
check_invalid "$LINENO" intersection -p 'polygon:=[0.0,0.0,1.0,1.0,0.0,1.0,1.0,0.0]'
check_invalid "$LINENO" area -p 'polygon:=[0.0,0.0,0.0001,0.0001,0.0002,0.0002]'
check_invalid "$LINENO" polygon -p 'polygon:=[0,0,0,1,1,0]'
for value in 0.0 -1.0 .nan .inf 3; do
    check_invalid "$LINENO" k_sigma -p "$polygon" -p "k_sigma:=$value"
    check_invalid "$LINENO" timeout -p "$polygon" -p "timeout:=$value"
done

start_node() {
    env --default-signal=INT setsid ros2 run gnss_fence fence_monitor --ros-args \
        -p "$polygon" \
        "$@" >"$logs/node" 2>&1 &
    node=$!
    groups+=("$node")
}

start_sender() {
    local lat=$1 lon=$2 v=$3 status=${4:-0} covariance_type=${5:-2}
    env --default-signal=INT setsid ros2 topic pub -r 10 /fix sensor_msgs/msg/NavSatFix \
        "{status: {status: $status}, latitude: $lat, longitude: $lon,
        position_covariance: [$v,0,0,0,$v,0,0,0,$v],
        position_covariance_type: $covariance_type}" >"$logs/pub" 2>&1 &
    sender=$!
    groups+=("$sender")
}

start_reader() {
    local topic=$1 type=$2
    shift 2
    : >"$logs/$topic"
    env --default-signal=INT setsid ros2 topic echo --no-daemon "$@" \
        --field data "/fence/$topic" "std_msgs/msg/$type" \
        >"$logs/$topic" 2>"$logs/$topic.err" &
    reader=$!
    groups+=("$reader")
}

wait_log() {
    local file=$1 value=$2 count=$3 deadline=$((SECONDS + 20))
    until [ "$(grep -Fxc -- "$value" "$file")" -ge "$count" ]; do
        (( SECONDS >= deadline )) && return 1
        sleep 0.1
    done
}

start_node -p timeout:=3600.0

check_case() {
    local line=$1 lat=$2 lon=$3 v=$4 state=$5 margin=$6
    local sender state_reader margin_reader reader
    start_sender "$lat" "$lon" "$v" "${7:-0}" "${8:-2}"
    start_reader state String --once
    state_reader=$reader
    start_reader margin Float64 --once
    margin_reader=$reader
    wait_log "$logs/state" "$state" 1 || ng "$line"
    wait_log "$logs/margin" '---' 1 || ng "$line"
    stop_group "$state_reader"
    stop_group "$margin_reader"
    [ "$(sed '/^---$/d' "$logs/state")" = "$state" ] || ng "$line"
    awk -v expected="$margin" '
        NF && $0 != "---" {
            count++; delta = $1 - expected
            if (delta < 0) delta = -delta
            if (expected == "nan") ok = ($1 == "nan")
            else ok = ($1 != "nan" && delta <= 0.05)
        }
        END { exit !(count == 1 && ok) }
    ' "$logs/margin" || ng "$line"
    stop_group "$sender"
}

check_case "$LINENO" 35.00045 140.00055 1 inside 49.92
check_case "$LINENO" 35.00045 140.00055 900 uncertain 49.92
check_case "$LINENO" 35.00045 140.0020 1 outside -82.16
check_case "$LINENO" 35.00045 140.00002 4 uncertain 1.83

check_case "$LINENO" 35.00045 140.00055 1 unknown nan -1
check_case "$LINENO" 35.00045 140.00055 1 unknown nan 0 0
check_case "$LINENO" .nan 140.00055 1 unknown nan

kill -INT -- "-$node" 2>/dev/null || ng "$LINENO"
if ! wait_group "$node" 10; then
    ng "$LINENO"
    kill -KILL -- "-$node" 2>/dev/null
fi
wait "$node" || ng "$LINENO"
check_no_traceback "$LINENO"

# 起動直後の途絶、測位の復帰、再途絶を確認する。
start_node
start_reader state String
state_reader=$reader
start_reader margin Float64
wait_log "$logs/state" unknown 2 || ng "$LINENO"
wait_log "$logs/margin" nan 2 || ng "$LINENO"
start_sender 35.00045 140.00055 1
wait_log "$logs/state" inside 20 || ng "$LINENO"
if sed -n '/^inside$/,$p' "$logs/state" | grep -q unknown; then
    ng "$LINENO"
fi
stop_group "$sender"
state_count=$(grep -Fxc unknown "$logs/state")
margin_count=$(grep -Fxc nan "$logs/margin")
wait_log "$logs/state" unknown "$((state_count + 2))" || ng "$LINENO"
wait_log "$logs/margin" nan "$((margin_count + 2))" || ng "$LINENO"
stop_group "$node"
check_no_traceback "$LINENO"
stop_group "$state_reader"
stop_group "$reader"

check_launch() {
    local line=$1 variance=$2 node sender reader
    shift 2
    env --default-signal=INT setsid ros2 launch gnss_fence gnss_fence.launch.py \
        "$@" >"$logs/node" 2>&1 &
    node=$!
    groups+=("$node")
    start_reader state String
    start_sender 35.00045 140.00055 "$variance"
    wait_log "$logs/state" inside 1 || ng "$line"
    stop_group "$sender"
    stop_group "$reader"
    stop_group "$node"
    check_no_traceback "$line"
    if grep -q 'process has died' "$logs/node"; then
        ng "$line"
    fi
}

check_launch "$LINENO" 1
cat >"$logs/config.yaml" <<'EOF'
fence_monitor:
  ros__parameters:
    polygon: [35.0, 140.0, 35.0, 140.0011, 35.0009, 140.0011, 35.0009, 140.0]
    k_sigma: 1.0
    timeout: 2.0
EOF
check_launch "$LINENO" 900 "config:=$logs/config.yaml"

if [ "$res" != 0 ]; then
    cat "$logs"/*
fi
[ "${res}" = 0 ] && echo OK
exit $res

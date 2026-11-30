#!/usr/bin/env bash
# examples/ のサンプル (talker_listener・turtlesim・custom_types) を、利用者と同じ道で ROS 2 (Jazzy) と動かして確かめる。
# pip の juiz-cli と juiz broker install ros2 を使い、cargo でビルドした juiz は使わない。
# CI の ros:jazzy のジョブ (.github/workflows/ros2.yml の examples) で走らせる。ROS 2 の setup.bash を source してから呼ぶこと。
#
#   source /opt/ros/jazzy/setup.bash
#   ARCHIVE=dist/juiz_broker-ros2-<版>-abi<N>-x86_64-unknown-linux-gnu.tar.gz scripts/ros2-examples.sh
#
# 環境変数:
#   JUIZ       juiz コマンド (既定は PATH の juiz。pip install juiz-cli で入れたもの)
#   ARCHIVE    juiz broker install ros2 --from に渡すアーカイブ。空なら Releases から入れる (juiz broker install ros2)
#   TELEOP     teleop_twist の .juizapp (既定は Releases の v0.1.2 を取ってくる)
#   OUT        ログの置き場所 (既定 target/ros2-examples)
#   TIMEOUT    1 つの確かめの待ち時間の秒 (既定 30)
set -u
cd "$(dirname "$0")/.."
ROOT=$(pwd)
JUIZ=${JUIZ:-juiz}
OUT=${OUT:-$ROOT/target/ros2-examples}
TIMEOUT=${TIMEOUT:-30}
export RCUTILS_LOGGING_BUFFERED_STREAM=0
export PYTHONUNBUFFERED=1

log() { echo "[ros2-examples] $*"; }
fail() { echo "[ros2-examples] FAIL: $*" >&2; FAILED=1; }
FAILED=0
PIDS=()
stop_all() {
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
  sleep 1
  for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
  PIDS=()
}
trap stop_all EXIT
bg() { # bg <log> <cmd...>: 裏で動かす
  local l=$1; shift
  "$@" >"$l" 2>&1 &
  PIDS+=($!)
}
wait_grep() { # wait_grep <file> <pattern>: TIMEOUT 秒まで待つ
  local i
  for ((i = 0; i < TIMEOUT * 2; i++)); do
    grep -q -- "$2" "$1" 2>/dev/null && return 0
    sleep 0.5
  done
  return 1
}

if [ -z "${AMENT_PREFIX_PATH:-}" ]; then
  echo "ROS 2 is not sourced: source /opt/ros/<distro>/setup.bash first" >&2
  exit 2
fi

rm -rf "$OUT"
mkdir -p "$OUT"
work="$OUT/examples"
cp -r "$ROOT/examples" "$work"
"$JUIZ" --version | tee "$OUT/versions.txt"

# --- 入れる (juiz broker install ros2) ---
export JUIZ_BROKER_HOME="$OUT/brokers"
if [ -n "${ARCHIVE:-}" ]; then
  "$JUIZ" broker install ros2 --from "$ARCHIVE" | tee -a "$OUT/versions.txt" || exit 1
else
  "$JUIZ" broker install ros2 | tee -a "$OUT/versions.txt" || exit 1
fi
"$JUIZ" broker list | tee -a "$OUT/versions.txt"

# --- talker_listener ---
cd "$work/talker_listener"
log "talker_listener: juiz talker -> demo_nodes_cpp listener"
bg "$OUT/talker.log" "$JUIZ" -f talker.conf -d
bg "$OUT/ros-listener.log" ros2 run demo_nodes_cpp listener
wait_grep "$OUT/ros-listener.log" "I heard: \[Hello from juiz" || fail "the ROS 2 listener did not hear the juiz talker"
stop_all

log "talker_listener: demo_nodes_cpp talker -> juiz listener"
bg "$OUT/listener.log" "$JUIZ" -f listener.conf -d
bg "$OUT/ros-talker.log" ros2 run demo_nodes_cpp talker
wait_grep "$OUT/listener.log" "I heard: \[Hello World" || fail "the juiz listener did not hear the ROS 2 talker"
stop_all

# --- turtlesim ---
cd "$work/turtlesim"
log "turtlesim: teleop_twist -> twist2d_to_twist -> /turtle1/cmd_vel -> turtlesim"
TELEOP=${TELEOP:-$OUT/teleop_twist-0.1.2.juizapp}
[ -f "$TELEOP" ] || curl -fsSL -o "$TELEOP" https://github.com/OpenJUIZ/teleop_twist/releases/download/v0.1.2/teleop_twist-0.1.2.juizapp || exit 1
"$JUIZ" idl -g python -o gen juiz_std/geometry.jidl >/dev/null || exit 1
QT_QPA_PLATFORM=offscreen bg "$OUT/turtlesim.log" ros2 run turtlesim turtlesim_node
bg "$OUT/teleop.log" "$JUIZ" run "$TELEOP" --depend mobile_sim=none
wait_grep "$OUT/teleop.log" "HTTP broker" || fail "teleop_twist did not start"
bg "$OUT/bridge.log" "$JUIZ" -f bridge.conf -d
sleep 5
before=$(timeout 10 ros2 topic echo /turtle1/pose --once --field x 2>/dev/null | grep -E '^-?[0-9]' | head -n 1)
# 画面の代わりに teleop_twist の set_command を呼び続ける (0.5 秒届かないと 0 になる)
id="http://localhost:8002/container_process/set_command0::teleop_twist_set_command:teleop0"
url="http://localhost:8002/api/container_process/call?identifier=$(python3 -c 'import sys, urllib.parse; print(urllib.parse.quote(sys.argv[1], safe=""))' "$id")"
for _ in $(seq 20); do
  curl -fs -X PATCH -H 'Content-Type: application/json' -d '{"vx": 1.0}' "$url" >/dev/null || true
  sleep 0.2
done
after=$(timeout 10 ros2 topic echo /turtle1/pose --once --field x 2>/dev/null | grep -E '^-?[0-9]' | head -n 1)
log "turtle1 x: $before -> $after"
python3 -c 'import sys; a, b = float(sys.argv[1]), float(sys.argv[2]); sys.exit(0 if b - a > 0.5 else 1)' "${before:-0}" "${after:-0}" \
  || fail "the turtle did not move forward ($before -> $after)"
stop_all

# --- custom_types ---
cd "$work/custom_types"
log "custom_types: building the message packages"
"$JUIZ" idl import-ros2 ros2_ws/src/alarm_msgs/msg/Alarm.msg -o idl >/dev/null || exit 1
"$JUIZ" idl -I idl -g python -o gen types/robot.jidl idl/ros2/alarm_msgs/msg/Alarm.jidl >/dev/null || exit 1
"$JUIZ" idl export-ros2 types/robot.jidl -o ros2_ws/src || exit 1
(cd ros2_ws && colcon build --event-handlers console_direct+ >"$OUT/colcon.log" 2>&1) || { cat "$OUT/colcon.log"; exit 1; }
set +u
# shellcheck disable=SC1091
source ros2_ws/install/setup.bash
set -u
log "custom_types: juiz demo.robot.BatteryState -> rclpy, rclpy alarm_msgs/msg/Alarm -> juiz"
bg "$OUT/custom_types.log" "$JUIZ" -f custom_types.conf -d
bg "$OUT/battery_listener.log" python3 ros2/battery_listener.py
bg "$OUT/alarm_talker.log" python3 ros2/alarm_talker.py
wait_grep "$OUT/battery_listener.log" "battery0: " || fail "battery_listener.py did not get /battery"
wait_grep "$OUT/custom_types.log" "alarm: \[INFO\] alarm [0-9]* from ROS 2" || fail "juiz did not get /alarm"
ros2 topic info /battery >"$OUT/battery-info.txt" 2>&1
grep -q "demo_robot_msgs/msg/BatteryState" "$OUT/battery-info.txt" || fail "/battery is not demo_robot_msgs/msg/BatteryState"
stop_all

if [ "$FAILED" != 0 ]; then
  log "some checks failed (logs: $OUT)"
  exit 1
fi
log "all examples passed"

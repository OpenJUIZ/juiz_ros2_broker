#!/usr/bin/env bash
# ROS 2 そのもの (Jazzy) と ROS 2 ブローカーの Topic の層が両向きに通じることを確かめる (ros2-broker.md §5.6・§11)。
# CI の ros:jazzy のジョブ (.github/workflows/ros2.yml) で走らせる。ROS 2 の setup.bash を source してから呼ぶこと。
#
#   cargo build --example ros2_interop
#   source /opt/ros/jazzy/setup.bash
#   scripts/ros2-interop.sh
#
# 相手の juiz のアプリは examples/ros2_interop.rs。rmw (RMWS、既定は Fast DDS と Cyclone DDS) ごとに次を確かめる。
#
# - juiz → ROS: ros2 topic echo で /chatter (std_msgs/msg/String)、/cmd_vel (juiz_std.geometry.Twist →
#   geometry_msgs/msg/Twist)、/status (独自型 acme.robot.Status → acme_robot_msgs/msg/Status。.msg を書き出して
#   colcon でビルドしたパッケージで読む)。demo_nodes_cpp の listener で /chatter
# - ROS → juiz: ros2 topic pub で /ros_chatter・/ros_twist・/ros_status、demo_nodes_cpp の talker で /ros_chatter
# - 汎用の型 (§8): 型の無い /untyped が juiz_msgs/msg/Value で出て、Python の juiz_value で読める。/juiz/get_schema に
#   ros2 service call と juiz_value.get_schema で答える。juiz_value.encode で書いた /ros_generic が juiz に届く
# - ノードとして見える (ros2 node list、ros2 topic info -v のノード名)。独自型の型ハッシュ (RIHS01) が、ROS 2 で
#   ビルドした型のものと同じ
# - 書き手の USER_DATA の juiz=<uuid>; (§9.2) を ROS 2 の rmw が気にしない (上の echo・listener が受け取れること)
#
# 環境変数:
#   BIN      examples/ros2_interop の実行ファイル (既定 target/debug/examples/ros2_interop)
#   OUT      ログの置き場所 (既定 target/ros2-interop)
#   RMWS     試す rmw (既定 "rmw_fastrtps_cpp rmw_cyclonedds_cpp")
#   TIMEOUT  1 つの確かめの待ち時間の秒 (既定 30)
set -u
cd "$(dirname "$0")/.."
ROOT=$(pwd)
BIN=${BIN:-$ROOT/target/debug/examples/ros2_interop}
OUT=${OUT:-$ROOT/target/ros2-interop}
TIMEOUT=${TIMEOUT:-30}
read -r -a RMW_LIST <<<"${RMWS:-rmw_fastrtps_cpp rmw_cyclonedds_cpp}"
export RCUTILS_LOGGING_BUFFERED_STREAM=0

log() { echo "[ros2-interop] $*"; }

if [ -z "${AMENT_PREFIX_PATH:-}" ]; then
  echo "ROS 2 is not sourced: source /opt/ros/<distro>/setup.bash first" >&2
  exit 2
fi
if [ ! -x "$BIN" ]; then
  echo "$BIN is not built: cargo build --example ros2_interop" >&2
  exit 2
fi

rm -rf "$OUT"
mkdir -p "$OUT/ws/src"
{
  echo "date: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  [ -r /etc/os-release ] && . /etc/os-release && echo "os: $PRETTY_NAME"
  echo "ros: ${ROS_DISTRO:-?}"
  for p in rmw-fastrtps-cpp rmw-cyclonedds-cpp fastrtps cyclonedds demo-nodes-cpp ros2topic; do
    v=$(dpkg-query -W -f='${Version}' "ros-${ROS_DISTRO:-jazzy}-$p" 2>/dev/null) && [ -n "$v" ] && echo "ros-${ROS_DISTRO:-jazzy}-$p: $v"
  done
} | tee "$OUT/versions.txt"

# 独自型のパッケージを juiz idl export-ros2 と同じ道で書き出し、juiz_msgs (汎用の型と読み取りライブラリ) と一緒にビルドする
log "writing acme_robot_msgs, building it and juiz_msgs"
"$BIN" write-msgs "$OUT/ws/src" || exit 1
cp -r "$ROOT/ros2/juiz_msgs" "$OUT/ws/src/"
(cd "$OUT/ws" && colcon build --event-handlers console_direct+ >"$OUT/colcon.log" 2>&1) || { cat "$OUT/colcon.log"; exit 1; }
# juiz_msgs の C++ の読み取りライブラリの試験 (test_juiz_value)
(cd "$OUT/ws" && colcon test --packages-select juiz_msgs >"$OUT/colcon-test.log" 2>&1 && colcon test-result --verbose >>"$OUT/colcon-test.log" 2>&1) \
  || { cat "$OUT/colcon-test.log"; exit 1; }
# ROS 2 の setup.bash は未定義の変数を読むので、source の間だけ set -u をやめる
set +u
# shellcheck disable=SC1091
source "$OUT/ws/install/setup.bash"
set -u

RESULTS=()
FAILED=0
check() {
  local name=$1
  shift
  if "$@"; then
    RESULTS+=("PASS $name")
  else
    RESULTS+=("FAIL $name")
    FAILED=1
  fi
}

# ファイルに文字列が現れるまで待つ
wait_for() {
  local file=$1 text=$2 i
  for ((i = 0; i < TIMEOUT * 5; i++)); do
    grep -qF -- "$text" "$file" 2>/dev/null && return 0
    sleep 0.2
  done
  echo "--- $file (no '$text')"
  tail -n 30 "$file" 2>/dev/null
  return 1
}

echo_once() { # topic type file text...
  local topic=$1 type=$2 file=$3
  shift 3
  timeout "$TIMEOUT" ros2 topic echo --once "$topic" "$type" >"$file" 2>&1
  local t
  for t in "$@"; do
    grep -qF -- "$t" "$file" || { echo "--- $file (no '$t')"; cat "$file"; return 1; }
  done
}

pub_and_wait() { # topic type value juiz_log text...
  local topic=$1 type=$2 value=$3 file=$4
  shift 4
  timeout "$TIMEOUT" ros2 topic pub --times 30 -r 10 "$topic" "$type" "$value" >/dev/null 2>&1 &
  local pub=$! t ok=0
  for t in "$@"; do
    wait_for "$file" "$t" || ok=1
  done
  kill "$pub" 2>/dev/null
  wait "$pub" 2>/dev/null
  return $ok
}

pub_generic() { # dir
  local dir=$1
  timeout 60 python3 "$ROOT/scripts/ros2-value-check.py" pub >"$dir/value_pub.log" 2>&1 &
  local pub=$! ok=0
  wait_for "$dir/juiz.log" 'RECV ros_generic {"from":"ros","n":7}' || ok=1
  kill "$pub" 2>/dev/null
  wait "$pub" 2>/dev/null
  return $ok
}

same_type_hash() { # topic dir
  local topic=$1 dir=$2
  # 読み手 (ROS 2 でビルドした型) を立てて、書き手 (juiz) と読み手の型ハッシュを比べる
  # 読み手が見えるまでの時間は rmw と機械で違う (Fast DDS では 5 秒で見えないことがある) ので、決め打ちで待たずに見えるまで聞き直す
  timeout 60 ros2 topic echo "$topic" acme_robot_msgs/msg/Status >/dev/null 2>&1 &
  local echo_pid=$! i
  for ((i = 0; i < 25; i++)); do
    sleep 2
    ros2 topic info -v --no-daemon "$topic" >"$dir/info_status.log" 2>&1
    grep -q 'Endpoint type: SUBSCRIPTION' "$dir/info_status.log" && break
  done
  kill "$echo_pid" 2>/dev/null
  wait "$echo_pid" 2>/dev/null
  cat "$dir/info_status.log"
  grep -q 'Node name: juiz_interop' "$dir/info_status.log" || return 1
  local hashes
  hashes=$(grep -o 'RIHS01_[0-9a-f]*' "$dir/info_status.log" | sort | uniq -c)
  echo "$hashes"
  [ "$(echo "$hashes" | wc -l)" -eq 1 ] && [ "$(echo "$hashes" | awk '{print $1}')" -ge 2 ]
}

DOMAIN=60
for rmw in "${RMW_LIST[@]}"; do
  DOMAIN=$((DOMAIN + 1))
  dir="$OUT/$rmw"
  mkdir -p "$dir"
  log "$rmw (domain $DOMAIN)"
  export RMW_IMPLEMENTATION=$rmw ROS_DOMAIN_ID=$DOMAIN
  ros2 daemon stop >/dev/null 2>&1
  RUST_LOG=${RUST_LOG:-juiz_ros2_broker=info} "$BIN" run "$OUT/ws/src" >"$dir/juiz.log" 2>"$dir/juiz.err" &
  juiz=$!
  if ! wait_for "$dir/juiz.log" READY; then
    cat "$dir/juiz.err"
    RESULTS+=("FAIL $rmw: start")
    FAILED=1
    kill "$juiz" 2>/dev/null
    continue
  fi

  check "$rmw: ros2 node list" bash -c "sleep 3; ros2 node list --no-daemon | tee '$dir/nodes.log' | grep -qx /juiz_interop"
  check "$rmw: echo /chatter (string)" echo_once /chatter std_msgs/msg/String "$dir/echo_chatter.log" "data: juiz says"
  check "$rmw: echo /cmd_vel (juiz_std Twist)" echo_once /cmd_vel geometry_msgs/msg/Twist "$dir/echo_cmd_vel.log" "z: 0.25"
  check "$rmw: echo /status (own type)" echo_once /status acme_robot_msgs/msg/Status "$dir/echo_status.log" \
    "name: juiz" "mode: RUN" "speed: 2.0" "total: 1099511627776" "- 3.5"
  check "$rmw: type hash of the own type" same_type_hash /status "$dir"
  check "$rmw: echo /untyped (juiz_msgs/msg/Value)" echo_once /untyped juiz_msgs/msg/Value "$dir/echo_untyped.log" \
    "encoding: msgpack"
  check "$rmw: juiz_value reads /untyped and /juiz/get_schema" bash -c \
    "timeout 60 python3 '$ROOT/scripts/ros2-value-check.py' read >'$dir/value_read.log' 2>&1; cat '$dir/value_read.log'; \
     grep -qF '\"tags\": [\"juiz\", \"generic\"]' '$dir/value_read.log' && grep -q 'SCHEMA acme.robot.Status@sha256:' '$dir/value_read.log' \
     && grep -q 'UNKNOWN None' '$dir/value_read.log'"
  check "$rmw: ros2 service call /juiz/get_schema" bash -c \
    "timeout $TIMEOUT ros2 service call /juiz/get_schema juiz_msgs/srv/GetSchema '{type_name: acme.robot.Status}' >'$dir/get_schema.log' 2>&1; \
     cat '$dir/get_schema.log'; grep -q \"identifier='acme.robot.Status@sha256:\" '$dir/get_schema.log'"
  check "$rmw: demo listener <- /chatter" bash -c \
    "timeout 15 ros2 run demo_nodes_cpp listener >'$dir/listener.log' 2>&1; grep -q 'I heard: \[juiz says' '$dir/listener.log'"

  check "$rmw: pub /ros_chatter" pub_and_wait /ros_chatter std_msgs/msg/String "{data: hello from ros}" \
    "$dir/juiz.log" 'RECV ros_chatter {"data":"hello from ros"}'
  check "$rmw: pub /ros_twist" pub_and_wait /ros_twist geometry_msgs/msg/Twist "{linear: {x: 1.5}, angular: {z: -0.5}}" \
    "$dir/juiz.log" 'RECV ros_twist' '"x":1.5' '"z":-0.5'
  # 取り込んだ型は ROS 2 の .msg から作るので (import-ros2 と同じ)、float64[<=1] の limit は列になる
  check "$rmw: pub /ros_status (own type)" pub_and_wait /ros_status acme_robot_msgs/msg/Status \
    "{name: ros, count: 3, mode: RUN, wheels: [{speed: 1.5}], limit: [2.5], blob: [1, 2]}" \
    "$dir/juiz.log" 'RECV ros_status' '"name":"ros"' '"limit":[2.5]' '"blob":"AQI="' '"wheels":[{"speed":1.5}]'
  check "$rmw: juiz_value -> /ros_generic" pub_generic "$dir"
  check "$rmw: demo talker -> /ros_chatter" bash -c \
    "timeout 10 ros2 run demo_nodes_cpp talker --ros-args -r chatter:=ros_chatter >'$dir/talker.log' 2>&1; grep -q 'RECV ros_chatter {\"data\":\"Hello World: ' '$dir/juiz.log'"

  kill "$juiz" 2>/dev/null
  wait "$juiz" 2>/dev/null
  unset RMW_IMPLEMENTATION ROS_DOMAIN_ID
done
ros2 daemon stop >/dev/null 2>&1

echo
printf '%s\n' "${RESULTS[@]}" | tee "$OUT/results.txt"
exit $FAILED

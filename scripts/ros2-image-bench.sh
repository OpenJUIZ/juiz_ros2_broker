#!/usr/bin/env bash
# 画像など大きなデータの ROS 2 との確認とベンチ (ros2-broker.md §7.10、OpenJUIZ/juiz#672)。
# CI の ros:jazzy のジョブ (.github/workflows/ros2.yml) で走らせる。ROS 2 の setup.bash を source してから呼ぶこと。
#
#   cargo build --release --example ros2_image_relay
#   source /opt/ros/jazzy/setup.bash
#   scripts/ros2-image-bench.sh
#
# rmw (RMWS) ごとに:
#
# 1. juiz の中継 (examples/ros2_image_relay.rs) を動かし、scripts/ros2-image-bench.py check で
#    bgr8 → rgb8 の並べ替え・mono16・frame_id・PointCloud2 が ROS 2 (rclpy) と通じることを確かめる
# 2. 同じ中継で、720p・4K の rgb8 の画像と 10 万点の PointCloud2 の往復の時間を測る (rclpy → juiz → rclpy)
# 3. 比べる相手として、rclpy の中継 (同じ rmw 同士) で同じものを測る
#
# 結果は BENCH の行で $OUT/bench.txt に書く。ベンチの数字では失敗にしない (確かめの 1 だけ失敗にする)。
#
# 環境変数:
#   BIN      examples/ros2_image_relay の実行ファイル (既定 target/release/examples/ros2_image_relay)
#   OUT      ログの置き場所 (既定 target/ros2-image-bench)
#   RMWS     試す rmw (既定 "rmw_cyclonedds_cpp rmw_fastrtps_cpp")
set -u
cd "$(dirname "$0")/.."
ROOT=$(pwd)
BIN=${BIN:-$ROOT/target/release/examples/ros2_image_relay}
OUT=${OUT:-$ROOT/target/ros2-image-bench}
read -r -a RMW_LIST <<<"${RMWS:-rmw_cyclonedds_cpp rmw_fastrtps_cpp}"
PY="python3 $ROOT/scripts/ros2-image-bench.py"
export RCUTILS_LOGGING_BUFFERED_STREAM=0

log() { echo "[ros2-image-bench] $*"; }

if [ -z "${AMENT_PREFIX_PATH:-}" ]; then
  echo "ROS 2 is not sourced: source /opt/ros/<distro>/setup.bash first" >&2
  exit 2
fi
if [ ! -x "$BIN" ]; then
  echo "$BIN is not built: cargo build --release --example ros2_image_relay" >&2
  exit 2
fi
rm -rf "$OUT"
mkdir -p "$OUT"
: >"$OUT/bench.txt"
nproc_info="$(nproc) cpus, $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | xargs)"
echo "machine: $nproc_info" | tee -a "$OUT/bench.txt"

wait_ready() { # <log> <pid>
  for _ in $(seq 1 300); do
    grep -q READY "$1" 2>/dev/null && return 0
    kill -0 "$2" 2>/dev/null || return 1
    sleep 0.2
  done
  return 1
}

stop() { # <pid>
  kill "$1" 2>/dev/null
  wait "$1" 2>/dev/null
}

failed=0
domain=60
for rmw in "${RMW_LIST[@]}"; do
  export RMW_IMPLEMENTATION=$rmw
  domain=$((domain + 1))
  export ROS_DOMAIN_ID=$domain
  log "== $rmw (domain $domain)"

  RUST_LOG=${RUST_LOG:-info} "$BIN" >"$OUT/juiz-$rmw.log" 2>&1 &
  relay=$!
  if ! wait_ready "$OUT/juiz-$rmw.log" "$relay"; then
    log "FAIL: the juiz relay did not start"
    cat "$OUT/juiz-$rmw.log"
    failed=1
    stop "$relay"
    continue
  fi
  if timeout 120 $PY check 2>&1 | tee "$OUT/check-$rmw.log"; then
    log "ok: check ($rmw)"
  else
    log "FAIL: check ($rmw)"
    tail -50 "$OUT/juiz-$rmw.log"
    failed=1
  fi
  timeout 900 $PY bench "juiz relay ($rmw)" 2>&1 | tee -a "$OUT/bench.txt"
  stop "$relay"

  $PY relay >"$OUT/ros-relay-$rmw.log" 2>&1 &
  relay=$!
  if wait_ready "$OUT/ros-relay-$rmw.log" "$relay"; then
    timeout 900 $PY bench "rclpy relay ($rmw)" 2>&1 | tee -a "$OUT/bench.txt"
  else
    log "the rclpy relay did not start"
    cat "$OUT/ros-relay-$rmw.log"
  fi
  stop "$relay"
done

log "results:"
cat "$OUT/bench.txt"
exit $failed

#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 3 ] || [ "$#" -gt 4 ]; then
  echo "usage: run_one_mcd.sh DATASET PREPARED_BAG IMU_TOPIC [RATE]" >&2
  exit 2
fi

dataset=$1
bag=$2
imu_topic=$3
rate=${4:-0.7}

WS=${SAGA_WS:-$HOME/saga_ws}
ROOT=${MCD_OUT:-$HOME/saga_lio_results/mcd_viral}
result="$ROOT/results/$dataset"
lio_config="$WS/install/fast_lio/share/fast_lio/config/mcd_viral_mid70.yaml"
pgo_config="$WS/install/scan_context_pgo_tuned/share/scan_context_pgo_tuned/config/vlp_xsens_queue.yaml"
qos_file="$(dirname "$(readlink -f "$0")")/mcd_qos_overrides.yaml"

if [ ! -f "$bag/metadata.yaml" ]; then
  echo "missing prepared bag: $bag" >&2
  exit 1
fi

if [ -f "$result/.done" ] && [ -s "$result/optimized_poses.txt" ] && [ -s "$result/times.txt" ]; then
  echo "already done: $result"
  exit 0
fi

# Guard against concurrent SLAM runs
if ps -eo args | grep -E "[f]astlio_mapping_queued|[s]can_context_pgo_tuned" >/dev/null 2>&1; then
  echo "ERROR: another fastlio/pgo process is already running!" >&2
  ps -eo pid,args | grep -E "[f]astlio_mapping_queued|[s]can_context_pgo_tuned" >&2
  exit 1
fi

rm -rf "$result"
mkdir -p "$result/logs"

export ROS_DOMAIN_ID=48
set +u
source /opt/ros/humble/setup.bash
[ -n "${LIVOX_WS:-}" ] && source "$LIVOX_WS/install/setup.bash"
source "$WS/install/setup.bash"
set -u

run() { exec python3 -c "import signal,os,sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execv(sys.argv[1], sys.argv[1:])" "$@"; }

stop_node() {
  local pid=$1
  local max_wait=$2
  if [ -z "$pid" ] || ! kill -0 "$pid" 2>/dev/null; then
    return 0
  fi
  kill -INT "$pid" 2>/dev/null || true
  for _ in $(seq 1 "$max_wait"); do
    if ! kill -0 "$pid" 2>/dev/null; then
      wait "$pid" 2>/dev/null || true
      return 0
    fi
    sleep 1
  done
  echo "WARNING: force killing pid=$pid" >&2
  kill -KILL "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}

lio_pid=""
pgo_pid=""
cleanup() {
  set +e
  stop_node "$lio_pid" 30
  stop_node "$pgo_pid" 60
}
trap cleanup EXIT INT TERM

echo "$(date '+%F %T') START dataset=$dataset rate=$rate bag=$bag imu=$imu_topic"

run $WS/install/fast_lio_queued/lib/fast_lio_queued/fastlio_mapping_queued \
  --ros-args -r __node:=laser_mapping \
  --params-file "$lio_config" \
  -p "common.imu_topic:=$imu_topic" \
  -p "common.mp_proc_num:=4" \
  -p "common.processing_thread:=true" \
  -p "common.imu_queue_depth:=200000" \
  -p "pcd_save.pcd_save_en:=false" \
  -p "degeneracy.log_path:=$result/degeneracy.txt" \
  >"$result/logs/fastlio2.log" 2>&1 < /dev/null &
lio_pid=$!

run $WS/install/scan_context_pgo_tuned/lib/scan_context_pgo_tuned/scan_context_pgo_tuned \
  --ros-args -r __node:=scan_context_pgo \
  --params-file "$pgo_config" \
  -p "save_directory:=$result" \
  -p "attitude_sigma_deg:=0.0" \
  -p "loop_kernel:=cauchy" \
  -p "loop_cauchy_c:=3.0" \
  >"$result/logs/pgo.log" 2>&1 < /dev/null &
pgo_pid=$!

sleep 4
if ! kill -0 "$lio_pid" 2>/dev/null || ! kill -0 "$pgo_pid" 2>/dev/null; then
  echo "ERROR: node startup failed; inspect logs in $result/logs" >&2
  exit 1
fi

ros2 bag play "$bag" --rate "$rate" --disable-keyboard-controls \
  --topics /livox/lidar "$imu_topic" \
  --qos-profile-overrides-path "$qos_file" \
  >"$result/logs/bag_play.log" 2>&1

echo "$(date '+%F %T') play done, draining queues..."
progress() { stat -c %s "$result/times.txt" "$result/degeneracy.txt" 2>/dev/null | tr '\n' ' '; }
last=$(progress)
idle=0
# Poll every 5s up to 300s until both files stop growing for 20s
for _ in $(seq 1 60); do
  sleep 5
  now=$(progress)
  if [ "$now" = "$last" ]; then
    idle=$((idle + 5))
  else
    idle=0
    last=$now
  fi
  [ $idle -ge 20 ] && break
done

# Give SC-PGO a moment to finish any remaining loop ICP / iSAM2 step
sleep 3
stop_node "$lio_pid" 30
lio_pid=""
stop_node "$pgo_pid" 60
pgo_pid=""
trap - EXIT INT TERM

# Verify outputs & write run_meta.txt
n_times=$(wc -l < "$result/times.txt" 2>/dev/null || echo 0)
n_odom=$(wc -l < "$result/odom_poses.txt" 2>/dev/null || echo 0)
n_opt=$(wc -l < "$result/optimized_poses.txt" 2>/dev/null || echo 0)
n_loops=$(wc -l < "$result/loops.txt" 2>/dev/null || echo 0)
imu_starved=$(awk 'NF>=11 && $11<30 {c++} END{print c+0}' "$result/degeneracy.txt" 2>/dev/null || echo -1)
imu_med=$(awk 'NF>=11 {print $11}' "$result/degeneracy.txt" 2>/dev/null | sort -n | awk 'NR==1{a[0]=$1} {a[NR]=$1} END{if(NR>0) print a[int(NR/2)]; else print 0}')
att_line=$(grep "attitude factors added:" "$result/logs/pgo.log" | tail -n 1 || true)
gap_count=$(grep "odometry gap edges:" "$result/logs/pgo.log" 2>/dev/null | tail -n 1 | awk '{print $NF}' || true)
[ -z "$gap_count" ] && gap_count=0
clean_exit=$(grep -c "SC-PGO finished cleanly" "$result/logs/pgo.log" 2>/dev/null || true)
isam_frozen=$(grep -c -i "freeze\|Indeterminant" "$result/logs/pgo.log" 2>/dev/null || true)
mem_avail=$(awk '/MemAvailable:/ {print $2" "$3}' /proc/meminfo)

{
  echo "dataset=$dataset"
  echo "rate=$rate"
  echo "bag=$bag"
  echo "imu_topic=$imu_topic"
  echo "times_lines=$n_times"
  echo "odom_lines=$n_odom"
  echo "optimized_lines=$n_opt"
  echo "loops_accepted=$n_loops"
  echo "imu_starved_scans=$imu_starved"
  echo "imu_samples_median=$imu_med"
  echo "attitude_summary=$att_line"
  echo "gap_edges=$gap_count"
  echo "clean_exit=$clean_exit"
  echo "isam_frozen=$isam_frozen"
  echo "mem_available_after=$mem_avail"
} > "$result/run_meta.txt"

cat "$result/run_meta.txt"

if [ "$n_times" -lt 20 ] || [ "$n_times" -ne "$n_odom" ] || [ "$n_times" -ne "$n_opt" ]; then
  echo "ERROR: pose line mismatch or too few keyframes ($n_times / $n_odom / $n_opt)" >&2
  exit 1
fi

touch "$result/.done"
echo "$(date '+%F %T') COMPLETED $dataset (keyframes=$n_times loops=$n_loops imu_starved=$imu_starved)"

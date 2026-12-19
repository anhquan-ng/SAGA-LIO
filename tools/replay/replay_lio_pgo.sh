#!/bin/bash
# Replay a recorded bag through FAST-LIO (queued) + SC-PGO, isolated in its own ROS domain.
# Usage: replay_lio_pgo.sh <bag> <fast_lio_config.yaml> <output_dir> <ros_domain_id> [-p name:=value ...] [--pgo -p name:=value ...]
# -p arguments before --pgo override FAST-LIO parameters (e.g. -p preprocess.blind:=1.5),
# those after --pgo override SC-PGO parameters (e.g. --pgo -p sc_dist_thres:=0.4).
# Set PLAY_RATE (default 1.0) to play the bag slower or faster.
# Map saving inside FAST-LIO is always disabled (it holds every scan in RAM); SC-PGO saves the map.
if [ $# -lt 4 ]; then sed -n 2,5p "$0"; exit 1; fi
BAG=$1; CONFIG=$2; OUT=$3; export ROS_DOMAIN_ID=$4; shift 4
LIO_ARGS=(); PGO_ARGS=(); target=LIO
for a in "$@"; do
  if [ "$a" = "--pgo" ]; then target=PGO; elif [ $target = LIO ]; then LIO_ARGS+=("$a"); else PGO_ARGS+=("$a"); fi
done
WS=${SAGA_WS:-$HOME/saga_ws}   # colcon workspace that contains SAGA-LIO
[ -e "$OUT" ] && { echo "$OUT already exists"; exit 1; }
mkdir -p "$OUT/logs"
source /opt/ros/humble/setup.bash
[ -n "${LIVOX_WS:-}" ] && source "$LIVOX_WS/install/setup.bash"   # livox_ros_driver2 (needed by fast_lio_queued)
source $WS/install/setup.bash

# exec keeps the node in this background subshell's PID, so the signals below reach it.
run() { exec python3 -c "import signal,os,sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execv(sys.argv[1], sys.argv[1:])" "$@"; }
stop() { kill -INT "$1" 2>/dev/null; for _ in $(seq 1 60); do kill -0 "$1" 2>/dev/null || return 0; timeout 1 tail -f /dev/null; done; echo "killing $1"; kill -KILL "$1"; }

NORM=
if grep -q 'velodyne_points_corrected' "$CONFIG"; then
  run $WS/install/scan_context_pgo_tuned/lib/scan_context_pgo_tuned/normalize_velodyne_time.py \
    --ros-args -r __node:=velodyne_time_normalizer > "$OUT/logs/normalizer.log" 2>&1 < /dev/null &
  NORM=$!
fi
run $WS/install/fast_lio_queued/lib/fast_lio_queued/fastlio_mapping_queued --ros-args -r __node:=laser_mapping \
  --params-file "$CONFIG" -p pcd_save.pcd_save_en:=false "${LIO_ARGS[@]}" > "$OUT/logs/fastlio.log" 2>&1 < /dev/null &
LIO=$!
run $WS/install/scan_context_pgo_tuned/lib/scan_context_pgo_tuned/scan_context_pgo_tuned --ros-args -r __node:=scan_context_pgo \
  --params-file $WS/install/scan_context_pgo_tuned/share/scan_context_pgo_tuned/config/vlp_xsens_queue.yaml \
  -p save_directory:="$OUT" "${PGO_ARGS[@]}" > "$OUT/logs/pgo.log" 2>&1 < /dev/null &
PGO=$!
{ echo "bag=$BAG"; echo "config=$CONFIG"; echo "fast_lio_overrides=${LIO_ARGS[*]}"; echo "pgo_overrides=${PGO_ARGS[*]}"; echo "domain=$ROS_DOMAIN_ID"; echo "play_rate=${PLAY_RATE:-1.0}"; } > "$OUT/logs/run_info.txt"
timeout 5 tail -f /dev/null
echo "$(date +%T) play start ($OUT)"
# Deep player queues (see replay_qos_overrides.yaml); QOS_OVERRIDES= (empty) restores the default.
QOS_OVERRIDES="${QOS_OVERRIDES-$(dirname "$(readlink -f "$0")")/replay_qos_overrides.yaml}"
QOS_ARGS=(); [ -n "$QOS_OVERRIDES" ] && QOS_ARGS=(--qos-profile-overrides-path "$QOS_OVERRIDES")
echo "qos_overrides=$QOS_OVERRIDES" >> "$OUT/logs/run_info.txt"
ros2 bag play "$BAG" --topics /velodyne_points /imu/data --rate "${PLAY_RATE:-1.0}" "${QOS_ARGS[@]}" > "$OUT/logs/play.log" 2>&1
echo "$(date +%T) play done, draining"
# FAST-LIO (queued) may lag behind the bag on heavy settings: wait until no new keyframe
# or degeneracy-log line has appeared for 30 s (at most 15 min), then stop the nodes.
progress() { stat -c %s "$OUT/times.txt" "$OUT/degeneracy.txt" 2>/dev/null | tr '\n' ' '; }
last=$(progress); idle=0
for _ in $(seq 1 180); do
  timeout 5 tail -f /dev/null; now=$(progress)
  if [ "$now" = "$last" ]; then idle=$((idle + 5)); else idle=0; last=$now; fi
  [ $idle -ge 30 ] && break
done
stop $LIO; [ -n "$NORM" ] && stop $NORM; stop $PGO
echo "$(date +%T) finished: $(wc -l < "$OUT/times.txt" 2>/dev/null) keyframes"

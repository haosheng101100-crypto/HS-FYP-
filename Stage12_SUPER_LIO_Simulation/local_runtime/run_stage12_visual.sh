#!/usr/bin/env bash
# Official RViz visualization plus one native SITL sortie.
# Run in the user's graphical Ubuntu terminal (no sudo and no Docker).
set -euo pipefail
work="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$work/stage12-data/super_super_apm"
action="${1:-fly}"
[[ $action == fly || $action == view ]] || { echo "Usage: $0 [fly|view]"; exit 2; }
[[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] || { echo '没有桌面显示环境，请从 Ubuntu 桌面终端启动。'; exit 2; }
[[ -x "$repo/.build/native-env/lib/rviz2/rviz2" ]] || { echo 'RViz 不存在'; exit 2; }
[[ $(df -Pk "$repo" | awk 'END{print $4}') -ge 2097152 ]] || { echo '磁盘可用容量低于 2 GiB，停止。'; exit 2; }
# HOME is made project-local by native-run; keep the desktop's X authentication.
if [[ -z ${XAUTHORITY:-} && -f "$HOME/.Xauthority" ]]; then export XAUTHORITY="$HOME/.Xauthority"; fi
export QT_QPA_PLATFORM=xcb
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export STAGE12_VIS_ACTION="$action"
export STAGE12_VIS_WORK="$work"
export STAGE12_WORLD="${STAGE12_WORLD:-forest_hex20_dense.yaml}"
export STAGE12_SPEED="${STAGE12_SPEED:-4}"
export STAGE12_TAG="${STAGE12_TAG:-stage12-visual-$(date +%Y%m%d-%H%M%S)}"
export STAGE12_AUTOCLOSE="${STAGE12_AUTOCLOSE:-0}"
export STAGE12_PLANNER_CONFIG="${STAGE12_PLANNER_CONFIG:-super_planner_sitl_${STAGE12_SPEED}ms.yaml}"
[[ $STAGE12_PLANNER_CONFIG =~ ^[a-zA-Z0-9_-]+\.yaml$ && -f "$repo/hku_super/config/$STAGE12_PLANNER_CONFIG" ]] || { echo '无效规划配置'; exit 2; }
[[ $STAGE12_WORLD =~ ^[a-zA-Z0-9_-]+\.yaml$ && -f "$repo/sim/worlds/$STAGE12_WORLD" ]] || { echo '无效地图'; exit 2; }
[[ $STAGE12_SPEED =~ ^[24]$ && $STAGE12_TAG =~ ^[a-zA-Z0-9_-]+$ ]] || { echo '无效参数'; exit 2; }
exec "$repo/.build/native-run" bash -s <<'INNER'
set -eo pipefail
source "$ROS_SETUP"
source .build/lio_ws/install/setup.bash
source .build/ws_super/install/setup.bash
set -u
exec 9>"$STAGE12_VIS_WORK/.stage12_visual.lock"
if ! flock -n 9; then
  echo '已有第十二阶段可视化会话，拒绝重复启动。'
  exit 3
fi
export QT_QPA_PLATFORM=xcb
export QT_QPA_PLATFORM_PLUGIN_PATH="$CONDA_PREFIX/plugins/platforms"
pids=()
mkdir -p "$STAGE12_VIS_WORK/stage12_events"
event_file="$STAGE12_VIS_WORK/stage12_events/$STAGE12_TAG.jsonl"
lifecycle() {
  python3 - "$event_file" "$1" "${2:-}" "$$" <<'PYEVENT'
import datetime,json,os,sys
record=dict(time_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
            event=sys.argv[2],detail=sys.argv[3],launcher_pid=int(sys.argv[4]),
            tag=os.environ['STAGE12_TAG'],world=os.environ['STAGE12_WORLD'],
            planner_cores=os.environ.get('PLANNER_CORES','default'),
            static_world_once=os.environ.get('STAGE12_STATIC_WORLD_ONCE','1'),
            batch_world_prisms=os.environ.get('STAGE12_BATCH_WORLD_PRISMS','1'),
            rviz_fps=os.environ.get('STAGE12_RVIZ_FPS','30'),
            imu_worker=os.environ.get('STAGE12_IMU_WORKER','1'),
            sensor_publication_mode=os.environ.get('STAGE12_SENSOR_PUBLICATION_MODE','ASYNCHRONOUS'),
            sensor_transport=os.environ.get('STAGE12_SENSOR_TRANSPORT','udp_loopback'),
            planner_config=os.environ['STAGE12_PLANNER_CONFIG'],
            raycast_cpu_pulse_ms=os.environ.get('STAGE12_RAYCAST_CPU_PULSE_MS','0'),
            power_profile=os.environ.get('STAGE12_POWER_PROFILE','unspecified'))
with open(sys.argv[1],'a') as f: f.write(json.dumps(record,ensure_ascii=False)+'\n')
PYEVENT
}
stop_reason=launcher_exit
viz_prefix=()
if [[ -n ${STAGE12_VIS_CORES:-} ]]; then
  viz_prefix=(taskset -c "$STAGE12_VIS_CORES")
fi
flight_pid=""
stop_flight() {
  # Only stop the sortie created by this launcher, never another user's process.
  if [[ -n "$flight_pid" ]]; then
    lifecycle stop_requested "$stop_reason" || true
    for lock in /tmp/lio_avoid_sortie.lock /tmp/lio_avoid_sortie_super.lock; do
      [[ -r "$lock" ]] || continue
      IFS=: read -r pid locktag < "$lock" || true
      if [[ "$pid" =~ ^[0-9]+$ && "$locktag" == "$STAGE12_TAG-01-01" ]] && tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | grep -q 'run-mission.sh'; then
        kill -TERM "$pid" 2>/dev/null || true
      fi
    done
    kill -TERM -- "-$flight_pid" 2>/dev/null || true
    wait "$flight_pid" 2>/dev/null || true
    flight_pid=""
  fi
}
cleanup() {
  stop_flight
  for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done
  # GUI processes can hang in DDS/Qt shutdown. Bound the wait on our own children only.
  for ((i=0;i<10;i++)); do
    alive=0
    for p in "${pids[@]}"; do
      if kill -0 "$p" 2>/dev/null; then alive=1; fi
    done
    [[ $alive == 1 ]] || break
    sleep 0.5
  done
  for p in "${pids[@]}"; do
    if kill -0 "$p" 2>/dev/null; then kill -KILL "$p" 2>/dev/null || true; fi
    wait "$p" 2>/dev/null || true
  done
}
on_exit() {
  local status=$?
  lifecycle launcher_exit "$status" || true
  cleanup
}
trap on_exit EXIT
trap 'stop_reason=SIGINT; lifecycle received_signal SIGINT; exit 130' INT
trap 'stop_reason=SIGTERM; lifecycle received_signal SIGTERM; exit 143' TERM
lifecycle launcher_started "$STAGE12_VIS_ACTION"
printf '启动官方 RViz 2：%s，%s m/s\n' "$STAGE12_WORLD" "$STAGE12_SPEED"
# Fit the camera to the actual per-case map.
view=".build/stage12-current.rviz"
python3 - "$STAGE12_VIS_WORK/stage12_view.rviz" "sim/worlds/$STAGE12_WORLD" "$view" "${STAGE12_RVIZ_FPS:-30}" <<'PYVIEW'
import sys,yaml
cfg=yaml.safe_load(open(sys.argv[1]))
world=yaml.safe_load(open(sys.argv[2]))
fps=int(sys.argv[4])
if not 1 <= fps <= 60: raise SystemExit('RViz刷新帧率必须在1至60之间')
cfg['Visualization Manager']['Global Options']['Frame Rate']=fps
walls=world['arena']['walls']
x,y=walls['x'],walls['y']
camera=cfg['Visualization Manager']['Views']['Current']
camera['Focal Point'].update(X=sum(x)/2,Y=sum(y)/2,Z=1.0)
camera['Distance']=max(20,1.43*max(x[1]-x[0],y[1]-y[0]))
yaml.safe_dump(cfg,open(sys.argv[3],'w'),sort_keys=False)
PYVIEW
"${viz_prefix[@]}" "$CONDA_PREFIX/lib/rviz2/rviz2" -d "$view" >.build/rviz-live.log 2>&1 &
rviz_pid=$!; pids+=("$rviz_pid")
sleep 3
if ! kill -0 "$rviz_pid" 2>/dev/null; then
  echo "RViz 启动失败，本次不开始仿真。原因："; tail -20 .build/rviz-live.log
  exit 1
fi
world_publish_args=()
if [[ ${STAGE12_STATIC_WORLD_ONCE:-1} == 1 ]]; then world_publish_args=(--publish-once); fi
if [[ ${STAGE12_BATCH_WORLD_PRISMS:-1} == 1 ]]; then world_publish_args+=(--batch-prisms); fi
echo "静态障碍地图单次发布：${STAGE12_STATIC_WORLD_ONCE:-1}（节点保持在线，支持重新订阅）。"
"${viz_prefix[@]}" python3 sim/src/world_markers.py --world "$PWD/sim/worlds/$STAGE12_WORLD" --topic /sim/world/markers "${world_publish_args[@]}" >.build/rviz-world.log 2>&1 &
world_pid=$!; pids+=("$world_pid")
"${viz_prefix[@]}" python3 "$STAGE12_VIS_WORK/stage12_route_markers.py" --world "$PWD/sim/worlds/$STAGE12_WORLD" >.build/rviz-route.log 2>&1 &
route_pid=$!; pids+=("$route_pid")
viz_points=8000
if [[ ${STAGE12_DISPLAY_TEST:-} == short ]]; then viz_points=128; fi
printf 'RViz 辅助轨迹缓存 %s 点，绿色真值航迹保留。\n' "$viz_points"
"${viz_prefix[@]}" python3 scripts/viz_bridge.py --max-points "$viz_points" >.build/rviz-bridge.log 2>&1 &
bridge_pid=$!; pids+=("$bridge_pid")
read -ra tfline <<<"$(python3 - <<'PY'
import json,math
d=json.load(open('calib/calib.json'))
r,t=d['R_WL'],d['t_WL']
yaw=math.atan2(r[1][0],r[0][0])
print(*t,0,0,math.sin(yaw/2),math.cos(yaw/2),'world_w','lio_world')
PY
)"
"$CONDA_PREFIX/lib/tf2_ros/static_transform_publisher" "${tfline[@]}" >.build/rviz-tf.log 2>&1 &
tf_pid=$!; pids+=("$tf_pid")
"$CONDA_PREFIX/lib/tf2_ros/static_transform_publisher" --x 0 --y 0 --z 0 --qx 0 --qy 0 --qz 0 --qw 1 --frame-id lio_world --child-frame-id world >.build/rviz-frame-alias.log 2>&1 &
alias_pid=$!; pids+=("$alias_pid")
sleep 2
for p in "$rviz_pid" "$world_pid" "$route_pid" "$bridge_pid" "$tf_pid" "$alias_pid"; do
  if ! kill -0 "$p" 2>/dev/null; then
    echo '可视化节点启动失败，本次不开始仿真。'
    for log in .build/rviz-{live,world,route,bridge,tf,frame-alias}.log; do echo "--- $log"; tail -8 "$log"; done
    exit 1
  fi
done
echo 'RViz 与障碍场景已启动。'
lifecycle rviz_ready "$rviz_pid"
if [[ "$STAGE12_VIS_ACTION" == view ]]; then
  echo '当前仅显示场景，关闭 RViz 即退出。'
else
  tag="$STAGE12_TAG"
  echo "开始真机 SITL：$tag | $STAGE12_WORLD | $STAGE12_SPEED m/s"
  echo "CPU：SITL=${SIM_CORES:-0-3}, LiDAR=${SENSOR_CORES:-4-7}, LIO=${LIO_CORES:-8-11}, SUPER=${PLANNER_CORES:-12-15}, RViz=${STAGE12_VIS_CORES:-默认}"
  leg=35; total=300
  if [[ "$STAGE12_WORLD" == corridor* ]]; then leg=105; total=240; fi
  setsid env SORTIES=1 ATTEMPTS=1 BAG=0 LEG_TIMEOUT_S="$leg" TIMEOUT_S="$total" SUPER_CONFIG="$STAGE12_PLANNER_CONFIG" make fly MODE=sim WORLD="$STAGE12_WORLD" TAG="$tag" &
  flight_pid=$!
  lifecycle flight_started "$flight_pid"
  while kill -0 "$flight_pid" 2>/dev/null; do
    if ! kill -0 "$rviz_pid" 2>/dev/null; then
      echo 'RViz 已关闭，立即停止本轮，禁止不可见仿真。'
      stop_reason=rviz_closed
      lifecycle rviz_closed "$rviz_pid"
      stop_flight
      exit 125
    fi
    sleep 1
  done
  rc=0
  wait "$flight_pid" || rc=$?
  lifecycle flight_finished "$rc"
  flight_pid=""
  echo "本次仿真结束，退出状态 $rc。"
  if [[ "$STAGE12_AUTOCLOSE" == 1 ]]; then
    sleep 3
    exit "$rc"
  fi
  echo 'RViz 窗口保留供检查；关闭窗口即可清理显示进程。'
fi
wait "$rviz_pid" || true
exit "${rc:-0}"
INNER

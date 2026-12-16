#!/usr/bin/env bash
# 在统一 ROS2 通信环境中展示结果；仿真结束后交互终端保留日志直到按回车。
set -euo pipefail
smooth_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
smooth_workspace="$(cd -- "$smooth_dir/../.." && pwd)"
smooth_results="$smooth_workspace/smooth_results"
mkdir -p "$smooth_results/runtime_home"/{tmp,cache,config,data,state}
smooth_kind="${1:-flat}"
smooth_finish() {
  local smooth_status=$?
  trap - EXIT
  # 先释放运行锁，再等待查看日志；读日志期间允许下一次启动。
  if [ "${smooth_locked:-0}" = 1 ]; then flock -u 9; fi
  echo
  echo "流程已结束，退出码：$smooth_status"
  if [ -n "${smooth_run:-}" ]; then
    echo "本次结果：$smooth_run"
    echo "完整日志：$smooth_run/launch.log"
    echo "运动判定：$smooth_run/results.json；进程状态：$smooth_run/run_status.json"
  fi
  # 自动化或重定向输入不等待；人工运行默认保留终端，成功和失败均适用。
  if [ -t 0 ] && [ -t 1 ] && [ "${SMOOTH_NO_WAIT:-0}" != 1 ]; then
    read -r -p '终端日志已保留，查看完后按回车返回：' smooth_reply || echo
  fi
  exit "$smooth_status"
}
trap smooth_finish EXIT
case "$smooth_kind" in
  flat|slope|stairs|combined) ;;
  *) echo '用法：bash start_smooth_motion.sh [flat|slope|stairs|combined]' >&2; exit 2 ;;
esac
smooth_gui="${SMOOTH_GUI:-true}"
case "$smooth_gui" in
  true|false) ;;
  *) echo 'SMOOTH_GUI 只能是 true 或 false。' >&2; exit 2 ;;
esac
# 固定通信环境同一时间只允许一个展示，避免第二次启动干扰当前世界。
exec 9>"$smooth_results/.smooth_motion.lock"
if ! flock -n 9; then
  echo '已有展示正在运行，请先结束当前仿真；本次未启动新实例。' >&2
  exit 75
fi
smooth_locked=1
smooth_run="$(mktemp -d "$smooth_results/smooth_demo_${smooth_kind}_$(date +%Y%m%d_%H%M%S).XXXXXX")"
mkdir "$smooth_run/parameters"
# 保留本次实际读取的参数快照，便于复现图形结果。
cp -L "$smooth_workspace/src/go1_gazebo/config/"*.yaml "$smooth_run/parameters/"
# 通信与渲染环境同样留档，避免只保存机器人参数却遗漏图形运行条件。
cp -L "$smooth_dir/ros2_env.sh" "$smooth_dir/smooth_env.sh" "$smooth_run/"
# 同时留存控制源码与指纹，参数相同而算法迭代时也能追溯实际启动版本。
mkdir "$smooth_run/source_snapshot"
cp -L "$smooth_workspace/src/go1_gazebo/src/go1_gazebo/"*.py "$smooth_run/source_snapshot/"
(cd "$smooth_run/source_snapshot" && sha256sum ./*.py > source_sha256.txt)
echo "场景：$smooth_kind；结果：$smooth_run"
echo '完整检查结束后自动关闭仿真；运动结果及进程状态保存在本次结果目录。'
# 避免旧终端的 Python、DDS 或 Gazebo 环境影响本次展示。
env -i HOME="$smooth_results/runtime_home" USER="${USER:-$(id -un)}" \
  PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  LANG="${LANG:-C.UTF-8}" DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-}" \
  XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-}" \
  TMPDIR="$smooth_results/runtime_home/tmp" XDG_CACHE_HOME="$smooth_results/runtime_home/cache" \
  XDG_CONFIG_HOME="$smooth_results/runtime_home/config" XDG_DATA_HOME="$smooth_results/runtime_home/data" \
  XDG_STATE_HOME="$smooth_results/runtime_home/state" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  bash --noprofile --norc -c '
    set -eo pipefail
    source "$1/smooth_env.sh"
    export ROS_LOG_DIR="$3/ros_logs"
    python3 "$1/show_motion_parameters.py" "$2" "$3/parameters" "$3/runtime_environment.json"
    cd "$5"
    launch="${2}_check"
    set +e
    if [ "$2" = flat ]; then
      launch=locomotion_check
      ros2 launch go1_gazebo "$launch.launch.py" gui:="$4" output_dir:="$3" 2>&1 | tee "$3/launch.log"
    else
      terrain=terrain.yaml
      if [ "$2" = combined ]; then terrain=combined_terrain.yaml; fi
      ros2 launch go1_gazebo "$launch.launch.py" gui:="$4" output_dir:="$3" \
        config:="$PWD/src/go1_gazebo/config/$terrain" 2>&1 | tee "$3/launch.log"
    fi
    launch_status=$?
    set -e
    # launch 有时在检查失败或 GUI 崩溃后返回 0，必须独立核对运动结果与进程日志。
    python3 "$1/check_smooth_result.py" "$3" "$launch_status"
  ' _ "$smooth_dir" "$smooth_kind" "$smooth_run" "$smooth_gui" "$smooth_workspace"

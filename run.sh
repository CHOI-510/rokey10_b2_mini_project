#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
if [[ "${1:-}" == test ]]; then
  export PYTHONPATH="$ROOT/mini_common:$ROOT/mini_control:$ROOT/mini_tracking:$ROOT/mini_navigation:$ROOT/mini_vision:$ROOT/mini_fake:${PYTHONPATH:-}"
  exec python3 scripts/run_tests.py
fi
if [[ "${1:-}" == profile ]]; then shift; exec python3 scripts/host_profile.py "$@"; fi
if [[ "${1:-}" == plot ]]; then shift; exec python3 scripts/plot_run.py "$@"; fi
if [[ "${1:-}" == result ]]; then shift; exec python3 scripts/mark_result.py "$@"; fi
if [[ "${1:-}" == summarize ]]; then shift; exec python3 scripts/summarize_runs.py "$@"; fi
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then echo "ROS 2 Jazzy required"; exit 2; fi
source /opt/ros/jazzy/setup.bash
if [[ "${1:-}" == build ]]; then
  exec colcon build --base-paths "$ROOT" --symlink-install
fi
if [[ ! -f install/setup.bash ]]; then echo "Run ./run.sh build first"; exit 2; fi
source install/setup.bash
CONFIG="${MINI_CONFIG:-$ROOT/mini_bringup/config/system.yaml}"
SEARCH="${MINI_SEARCH:-$ROOT/mini_bringup/config/search.yaml}"
role="${1:-help}"; shift || true
case "$role" in
 fake|control|vision-global|vision-local|follow|robot|gui)
   export ROS_LOG_DIR="${ROS_LOG_DIR:-$ROOT/experiments/launch_logs/$(date -u +%Y%m%dT%H%M%S)_$(hostname)_${role}_$$}"
   mkdir -p "$ROS_LOG_DIR"
   echo "ROS_LOG_DIR=$ROS_LOG_DIR";;
esac
case "$role" in
 fake)
   # isolated domain by default; never use hardware domain for fake testing.
   export ROS_DOMAIN_ID="${MINI_FAKE_DOMAIN:-179}"
   fixture="$ROOT/mini_bringup/config/fake_partition_search.yaml"
   for arg in "$@"; do
     case "$arg" in
       scenario:=global_only|scenario:=local_only|scenario:=handoff|scenario:=loss_reacquire|scenario:=lost) fixture="$ROOT/mini_bringup/config/fake_search.yaml";;
     esac
   done
   exec ros2 launch mini_bringup fake.launch.py config_file:="$CONFIG" search_file:="$fixture" "$@";;
 control) exec ros2 launch mini_bringup control.launch.py config_file:="$CONFIG" search_file:="$SEARCH" "$@";;
 vision-global) exec ros2 launch mini_bringup vision_global.launch.py config_file:="$CONFIG" "$@";;
 vision-local) exec ros2 launch mini_bringup vision_local.launch.py config_file:="$CONFIG" "$@";;
 follow) exec ros2 launch mini_bringup follow.launch.py config_file:="$CONFIG" "$@";;
 robot) exec ros2 launch mini_bringup robot.launch.py config_file:="$CONFIG" "$@";;
 gui) exec ros2 launch mini_bringup gui.launch.py config_file:="$CONFIG" search_file:="$SEARCH" "$@";;
 start|stop)
   service="$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["topics"][sys.argv[2]])' "$CONFIG" "$role")"
   exec ros2 service call "$service" std_srvs/srv/Trigger '{}';;
 bag)
   kind="${1:-fake}"
   [[ "$kind" == fake || "$kind" == real ]] || { echo "Use ./run.sh bag fake|real"; exit 2; }
   mapfile -t topics < <(python3 -c 'import yaml,sys; t=yaml.safe_load(open(sys.argv[1]))["topics"]; print("\n".join(t[k] for k in ["global_observation","local_observation","estimate","mission","mode","health","search_state","runtime_metric","nav_cmd","follow_cmd","fake_cmd" if sys.argv[2]=="fake" else "hardware_cmd"]))' "$CONFIG" "$kind")
   mkdir -p "$ROOT/experiments/bags"
   exec ros2 bag record -o "$ROOT/experiments/bags/$(date -u +%Y%m%dT%H%M%S)_${kind}_$$" "${topics[@]}";;
 status) ros2 node list; ros2 topic list; ros2 action list; ros2 service list;;
 *) echo "Usage: ./run.sh {build|test|profile|plot|result|summarize|bag|fake|control|vision-global|vision-local|follow|robot|gui|start|stop|status}";;
esac

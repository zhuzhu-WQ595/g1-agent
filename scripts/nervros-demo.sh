#!/usr/bin/env bash
# One-shot launcher for the NervROS apartment demo on this machine.
# The official nervros.sh runs the agent on the host; here everything agent-side
# runs inside ros_dev_jazzy (it already has ROS 2 Jazzy, the built messages and
# the Rust toolchain), which also reaches the host LLM over host networking.
#
#   scripts/nervros-demo.sh          # stack + LLM + RViz windows + GUI (falls back to CLI chat)
#   scripts/nervros-demo.sh cli      # same but terminal chat instead of the GUI
#   scripts/nervros-demo.sh stop     # stop the stack and the LLM container
#
# First run needs the pieces installed once (see docs/learning-notes.md §8):
#   manage.sh build, data/worlds/nervros-apartment, the Qwen GGUF in HF cache.
set -uo pipefail
ROOT=/home/pc/grove-g1
cd "$ROOT"

MODE="${1:-gui}"
if [[ "$MODE" == stop ]]; then
    sg docker -c "./scripts/demos/nervros.sh stop"
    sg docker -c "workspace/src/nervros/scripts/local-llm.sh stop"
    exit 0
fi

say() { printf '\033[1m== %s\033[0m\n' "$*"; }

# --- 0. sanity checks ---------------------------------------------------------
sg docker -c "docker exec ros_dev_jazzy true" 2>/dev/null || {
    echo "ros_dev_jazzy is not running: ./scripts/manage.sh start first" >&2; exit 1; }
sg docker -c "docker exec ros_dev_jazzy bash -c 'test -d /root/data/worlds/nervros-apartment'" || {
    echo "missing saved world; copy it once:" >&2
    echo "  sg docker -c \"./scripts/manage.sh exec bash -c 'cp -r /root/workspace/src/canopy/canopy/doc/apartment /root/data/worlds/nervros-apartment'\"" >&2
    exit 1; }

AGENT_ENV='export PATH=$HOME/.cargo/bin:$PATH; cd /root/workspace/src/nervros;
export NERVROS_UDP_ONLY=1 NERVROS_EXTRA_IDL_PACKAGES="g1_msgs;canopy_msgs" \
  ROS_DOMAIN_ID=1 CARGO_TARGET_DIR=$HOME/.cache/nervros/target;
# r2r codegen reads the ament path at build time: keep workspace install sourced or a rebuild
# emits stub registries ("unknown interface type" for g1_msgs/canopy_msgs/nervros_interfaces).
source /root/workspace/install/setup.bash; source scripts/ros-env.sh'
exec_in() { sg docker -c "./scripts/manage.sh exec bash -c '$1'"; }

# --- 1. stack: sim + nav + MoveIt + canopy + executor (all in the container) ---
if sg docker -c "docker exec ros_dev_jazzy bash -c 'pgrep -f unitree_mujoco'" >/dev/null 2>&1; then
    say "stack already running - skipping bringup, only opening windows"
else
say "bringing up the apartment stack"
exec_in 'ros2 launch g1_bringup bringup.launch.py mode:=localization nav:=true \
  keepout:=true world:=apartment map:=/root/data/worlds/nervros-apartment/map.yaml \
  headless:=true rviz:=false cameras:=head,chest moveit:=true manipulation:=true \
  perception:=true detector:=mock activate_arm:=true activate_arm_delay_s:=8.0 \
  phrases:="mug_4=red mug,tray_1=wooden tray"' >/tmp/nr_bringup.log 2>&1 &

exec_in 'ros2 launch g1_bringup world_model.launch.py rviz:=false detector:=mock \
  cameras:=head,chest segmenter:=true world_dir:=/root/data/worlds/nervros-apartment' \
  >/tmp/nr_canopy.log 2>&1 &

exec_in 'wait_for () { local what=$1; shift; until eval "$*" > /dev/null 2>&1; do sleep 2; done; };
wait_for_nav2 () { wait_for Nav2 "timeout 10 ros2 service call \
  /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger | grep -q success=True"; };
wait_for_controller () { wait_for "$1" "timeout 10 ros2 control list_controllers | grep -qE \"^$1 .*\\\\<active\\\\>\""; };
wait_for_arm () { wait_for_controller arm_trajectory_controller; \
  wait_for "activate_arm" "! ros2 node list --no-daemon | grep -q g1_bringup_activate_arm"; };
wait_for_nav2 && wait_for_arm && ros2 launch g1_orchestration nervros_executor.launch.py \
  hands_empty_on_attach:=true learned_skills_dir:=/root/data/skills/g1 \
  arg_choices:="PickObject.object_id=mug_4;PickObject.phrase=red mug;PlaceInto.container_id=tray_1;PlaceInto.phrase=wooden tray;FindInView.phrase=mug|tray"' \
  >/tmp/nr_executor.log 2>&1 &
fi

# --- 2. local LLM (host-side container, blocks until the model answers) -------
say "starting the local LLM (llama.cpp + Qwen3.5-9B)"
export https_proxy=http://127.0.0.1:7890 http_proxy=http://127.0.0.1:7890 \
  no_proxy=127.0.0.1,localhost NO_PROXY=127.0.0.1,localhost
sg docker -c "workspace/src/nervros/scripts/local-llm.sh start" || {
    echo "LLM failed; if the GGUF is missing, see docs/learning-notes.md §8 step 2" >&2; exit 1; }

# --- 3. RViz windows (the chat variant opens none by default) ------------------
say "opening RViz windows"
exec_in 'rviz2 -d /root/workspace/install/g1_navigation/share/g1_navigation/config/g1_navigation.rviz' \
  >/tmp/rviz_nav.log 2>&1 &
exec_in 'rviz2 -d /root/workspace/install/g1_bringup/share/g1_bringup/config/world_model.rviz' \
  >/tmp/rviz_world.log 2>&1 &
exec_in 'ros2 launch g1_moveit_config moveit_rviz.launch.py' >/tmp/rviz_moveit.log 2>&1 &

# --- 4. agent frontend ---------------------------------------------------------
if [[ "$MODE" == gui ]] && \
   sg docker -c "docker exec ros_dev_jazzy bash -c 'test -x /root/.cache/nervros/target/debug/nervros-gui'"; then
    say "opening the NervROS app window"
    exec_in "$AGENT_ENV && /root/.cache/nervros/target/debug/nervros-gui \
      --profile /root/workspace/src/g1_bringup/config/nervros/nervros.toml" \
      >/tmp/nervros_gui.log 2>&1 &
    sleep 8
    if ! sg docker -c "docker exec ros_dev_jazzy bash -c 'pgrep -f nervros-gui'" >/dev/null; then
        echo "GUI failed to start (see /tmp/nervros_gui.log); falling back to the terminal chat" >&2
        MODE=cli
    fi
else
    MODE=cli
fi
if [[ "$MODE" == cli ]]; then
    say "opening the terminal chat (commands: /arm /yes N /stop)"
    x-terminal-emulator -e "$ROOT/scripts/nervros-chat.sh" &
fi

say "demo is up. Chat window $MODE; arm the robot and approve with /yes N (CLI) or the arm button (GUI)."

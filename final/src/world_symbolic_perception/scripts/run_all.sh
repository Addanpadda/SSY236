#!/usr/bin/env bash
# Starts the world_symbolic_perception stack in one terminal: Gazebo + TIAGo (+ MoveIt when
# grabbing the red book), the behaviour tree executor, and the chosen behaviour tree.
#
# Usage (from final/src): ./world_symbolic_perception/scripts/run_all.sh [--build] [--build-all] [--tree NAME]
#   --build       colcon build behaviortree_ros2 + world_symbolic_perception first
#   --build-all   colcon build the whole workspace first
#   --tree NAME   behaviour tree to start: GrabRedBook (default; find the red book by colour,
#                 align to the bookshelf, and grab & move the book) or WorldPerception

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$(cd "$SCRIPT_DIR/../.." && pwd)}"
PKG=world_symbolic_perception
KB_TEST_DIR="$WS/ssy236-dependencies/kb_interface/test"
LOG_DIR="$WS/log/${PKG}_run/$(date +%Y%m%d_%H%M%S)"

BUILD=""
TREE=GrabRedBook
EXIT_WHEN_DONE=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --build) BUILD="selected" ;;
        --build-all) BUILD="all" ;;
        --tree) TREE="${2:-}"; shift ;;
        --exit-when-done) EXIT_WHEN_DONE=1 ;;
        -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
        *) echo "Unknown argument: $1" >&2; exit 1 ;;
    esac
    shift
done

say() { printf '\033[1;36m[run_all]\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m[run_all] %s\033[0m\n' "$*" >&2; exit 1; }

case "$TREE" in
    GrabRedBook|GoToTable|WorldPerception) ;;
    *) die "Unknown tree '$TREE' (use GrabRedBook, GoToTable, or WorldPerception)" ;;
esac

MOVEIT=False
if [[ "$TREE" == "GrabRedBook" || "$TREE" == "GoToTable" ]]; then
    MOVEIT=True
fi

source_ros() {
    set +u
    source /opt/ros/humble/setup.bash
    [ -f /usr/share/gazebo/setup.sh ] && source /usr/share/gazebo/setup.sh
    [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
    set -u
}

source_ros
if [[ -n "$BUILD" ]]; then
    say "Building in $WS"
    cd "$WS"
    mkdir -p "$WS/install/behaviortree_cpp/share/behaviortree_cpp/bt_plugins"
    if [[ "$BUILD" == "all" ]]; then
        colcon build || die "Build failed"
    else
        colcon build --packages-select behaviortree_ros2 "$PKG" || die "Build failed"
    fi
    source_ros
fi
ros2 pkg prefix "$PKG" >/dev/null 2>&1 \
    || die "$PKG not found. Build first: scripts/run_all.sh --build"

if [[ "$TREE" == "WorldPerception" ]]; then
    if ! (exec 3<>/dev/tcp/127.0.0.1/27017) 2>/dev/null; then
        die "MongoDB is not reachable on localhost:27017. Start it (systemctl --user start mongod.service) and re-run."
    fi
    say "Clearing the knowledge base"
    python3 "$KB_TEST_DIR/clear_kb.py" || say "WARNING: could not clear the knowledge base"
fi

mkdir -p "$LOG_DIR"
say "Stopping any stale Gazebo processes"
pkill -9 -x gzserver 2>/dev/null || true
pkill -9 -x gzclient 2>/dev/null || true

PIDS=()
start() {
    local name="$1"; shift
    setsid "$@" >"$LOG_DIR/$name.log" 2>&1 &
    PIDS+=($!)
    say "Started $name (pid $!, log: $LOG_DIR/$name.log)"
}

cleanup() {
    local rc=$?
    trap - EXIT INT TERM
    say "Stopping everything"
    for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null; done
    sleep 5
    for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
    pkill -9 -x gzserver 2>/dev/null || true
    pkill -9 -x gzclient 2>/dev/null || true
    exit "$rc"
}
trap cleanup EXIT INT TERM

wait_for() {
    local desc="$1" timeout="$2"; shift 2
    local waited=0
    say "Waiting for $desc..."
    until "$@" >/dev/null 2>&1; do
        sleep 2; waited=$((waited + 2))
        if (( waited >= timeout )); then
            die "Timed out after ${timeout}s waiting for $desc (see logs in $LOG_DIR)"
        fi
    done
}
has_topic()   { local l; l="$(ros2 topic list   2>/dev/null)"; grep -qx "$1" <<<"$l"; }
has_service() { local l; l="$(ros2 service list 2>/dev/null)"; grep -qx "$1" <<<"$l"; }
has_action()  { local l; l="$(ros2 action list  2>/dev/null)"; grep -qx "$1" <<<"$l"; }
arm_tucked()  { ! pgrep -f "tuck_arm.py" >/dev/null 2>&1; }

start gazebo ros2 launch "$PKG" tiago_gazebo.launch.py \
    is_public_sim:=True base_type:=omni_base world_name:=custom_world moveit:=$MOVEIT
wait_for "Gazebo model states" 300 has_topic /gazebo/model_states
wait_for "TIAGo base controller" 300 has_topic /mobile_base_controller/cmd_vel_unstamped
wait_for "play_motion2 action server" 180 has_action /play_motion2
wait_for "TIAGo arm tucking to complete" 180 arm_tucked

if [[ "$MOVEIT" == "True" ]]; then
    wait_for "MoveIt move_group action" 180 has_action /move_action
    wait_for "Gripper trajectory action" 180 has_action /gripper_controller/follow_joint_trajectory
fi

if [[ "$TREE" == "WorldPerception" ]]; then
    start kb_interface ros2 launch kb_interface kb_interface.launch.py
    wait_for "the knowledge base services" 120 has_service /kb/update_kb
    start kb_debugger python3 "$KB_TEST_DIR/kb_state_debugger.py"
fi

start tree_executor ros2 launch "$PKG" tree_executor.launch.xml
wait_for "the behaviour tree action server" 180 has_action /behaviour_tree_server

if (( EXIT_WHEN_DONE )); then
    say "Running behaviour tree '$TREE' and waiting for completion (logs: $LOG_DIR)..."
    ros2 action send_goal /behaviour_tree_server \
        btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: $TREE}" \
        2>&1 | tee "$LOG_DIR/tree_$TREE.log"
    GOAL_RC=${PIPESTATUS[0]}
    say "=== tree_executor.log ==="
    cat "$LOG_DIR/tree_executor.log" || true
    if (( GOAL_RC != 0 )) || ! grep -q "Goal finished with status: SUCCEEDED" "$LOG_DIR/tree_$TREE.log"; then
        die "Behaviour tree '$TREE' did not succeed (see $LOG_DIR)"
    fi
    say "Behaviour tree '$TREE' SUCCEEDED!"
    exit 0
fi

start "tree_$TREE" ros2 action send_goal /behaviour_tree_server \
    btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: $TREE}"

say "Stack is up. Logs: $LOG_DIR   (e.g. tail -f $LOG_DIR/tree_executor.log)"
say "Red book detection image: ros2 run rqt_image_view rqt_image_view /table_detection/image"
say "Press Ctrl+C to stop everything."
while true; do sleep 3600; done

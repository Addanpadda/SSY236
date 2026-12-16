#!/usr/bin/env bash
# Starts the world_symbolic_perception stack in one terminal: Gazebo + TIAGo, the behaviour tree
# executor, and the chosen behaviour tree (sent as an action goal).
#
# Usage (from final/src): ./world_symbolic_perception/scripts/run_all.sh [--build] [--build-all] [--tree NAME]
#   --build       colcon build behaviortree_ros2 + world_symbolic_perception first
#   --build-all   colcon build the whole workspace first
#   --tree NAME   behaviour tree to start: GoToTable (default; find the table by its colour and
#                 drive to it) or WorldPerception (continuous
#                 symbolic perception, also starts the knowledge base; needs MongoDB on localhost:27017)
#
# Ctrl+C stops everything this script started.
# The detected table colour is published on /table_detection/image (e.g. ros2 run rqt_image_view rqt_image_view).
# GoToTable also starts the table learning node (T02); its online evaluation (confusion matrices etc.) is
# written to world_symbolic_perception/results/table_learning/ in the repo, replacing the previous run's.

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# scripts/ -> world_symbolic_perception/ -> workspace root (final/src: holds the packages plus build/, install/, log/)
WS="${WS:-$(cd "$SCRIPT_DIR/../.." && pwd)}"
PKG=world_symbolic_perception
KB_TEST_DIR="$WS/ssy236-dependencies/kb_interface/test"
LOG_DIR="$WS/log/${PKG}_run/$(date +%Y%m%d_%H%M%S)"
# The learning node's results go into the package source (not install/), so they can be committed
RESULTS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)/results/table_learning"

BUILD=""
TREE=GoToTable
while [[ $# -gt 0 ]]; do
    case "$1" in
        --build) BUILD="selected" ;;
        --build-all) BUILD="all" ;;
        --tree) TREE="${2:-}"; shift ;;
        -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
        *) echo "Unknown argument: $1" >&2; exit 1 ;;
    esac
    shift
done

say() { printf '\033[1;36m[run_all]\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m[run_all] %s\033[0m\n' "$*" >&2; exit 1; }

case "$TREE" in
    GoToTable|WorldPerception) ;;
    *) die "Unknown tree '$TREE' (use GoToTable or WorldPerception)" ;;
esac

source_ros() {
    set +u
    source /opt/ros/humble/setup.bash
    [ -f /usr/share/gazebo/setup.sh ] && source /usr/share/gazebo/setup.sh
    [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
    set -u
}

# --- Build -------------------------------------------------------------------------------------
source_ros
if [[ -n "$BUILD" ]]; then
    say "Building in $WS"
    cd "$WS"
    # The tree config lists behaviortree_cpp/bt_plugins as a plugin directory; it must exist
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

# --- Pre-flight --------------------------------------------------------------------------------
if [[ "$TREE" == "GoToTable" ]]; then
    for mod in sklearn numpy matplotlib; do
        python3 -c "import $mod" 2>/dev/null || die "Python module '$mod' is missing, so the table learning node cannot start. \
Rebuild the devcontainer (VS Code: 'Dev Containers: Rebuild Container'; the Dockerfile installs python3-sklearn) and re-run."
    done
fi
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

# --- Process management ------------------------------------------------------------------------
PIDS=()
start() {  # start <name> <command...>: runs in its own process group, logging to $LOG_DIR/<name>.log
    local name="$1"; shift
    setsid "$@" >"$LOG_DIR/$name.log" 2>&1 &
    PIDS+=($!)
    say "Started $name (pid $!, log: $LOG_DIR/$name.log)"
}

cleanup() {
    trap - EXIT INT TERM
    say "Stopping everything"
    for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null; done
    sleep 5  # SIGTERM lets ros2 launch shut its children down gracefully
    for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
    pkill -9 -x gzserver 2>/dev/null || true
    pkill -9 -x gzclient 2>/dev/null || true
    exit 0
}
trap cleanup EXIT INT TERM

wait_for() {  # wait_for <description> <timeout_s> <command...>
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
# Capture the list first: "ros2 ... | grep -q" would trip pipefail when grep exits early (SIGPIPE)
has_topic()   { local l; l="$(ros2 topic list   2>/dev/null)"; grep -qx "$1" <<<"$l"; }
has_service() { local l; l="$(ros2 service list 2>/dev/null)"; grep -qx "$1" <<<"$l"; }
has_action()  { local l; l="$(ros2 action list  2>/dev/null)"; grep -qx "$1" <<<"$l"; }

# --- 1. Gazebo + TIAGo -------------------------------------------------------------------------
start gazebo ros2 launch "$PKG" tiago_gazebo.launch.py \
    is_public_sim:=True base_type:=omni_base world_name:=custom_world
wait_for "Gazebo model states" 300 has_topic /gazebo/model_states
wait_for "TIAGo base controller" 300 has_topic /mobile_base_controller/cmd_vel_unstamped

# --- 2. Knowledge base (only the WorldPerception tree uses it) ---------------------------------
if [[ "$TREE" == "WorldPerception" ]]; then
    start kb_interface ros2 launch kb_interface kb_interface.launch.py
    wait_for "the knowledge base services" 120 has_service /kb/update_kb
    start kb_debugger python3 "$KB_TEST_DIR/kb_state_debugger.py"
fi

# --- 3. Table learning node (T02: learns to recognise the table online; GoToTable steers with it) ---
if [[ "$TREE" == "GoToTable" ]]; then
    start table_learning ros2 launch "$PKG" table_learning.launch.py output_dir:="$RESULTS_DIR"
    LEARN_PID="${PIDS[-1]}"
    say "Waiting for the table learning node..."
    for _ in $(seq 60); do
        has_topic /table_learning/detection && break
        kill -0 "$LEARN_PID" 2>/dev/null || die "The table learning node exited. See $LOG_DIR/table_learning.log"
        sleep 2
    done
    has_topic /table_learning/detection \
        || die "Timed out after 120s waiting for the table learning node (see $LOG_DIR/table_learning.log)"
fi

# --- 4. Behaviour tree executor + trigger the tree ---------------------------------------------
start tree_executor ros2 launch "$PKG" tree_executor.launch.xml
wait_for "the behaviour tree action server" 180 has_action /behaviour_tree_server
start "tree_$TREE" ros2 action send_goal /behaviour_tree_server \
    btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: $TREE}"

say "Stack is up. Logs: $LOG_DIR   (e.g. tail -f $LOG_DIR/tree_executor.log)"
say "Table detection image: ros2 run rqt_image_view rqt_image_view /table_detection/image"
[[ "$TREE" == "GoToTable" ]] && say "Learning node: /table_learning/image, /table_learning/metrics; results in $RESULTS_DIR"
say "Press Ctrl+C to stop everything."
while true; do sleep 3600; done

#!/usr/bin/env bash
# Starts the whole tiago_the_explorer stack in one terminal (replaces the 6 manual terminals in
# terminal_commands.txt): Gazebo + Nav2 + SLAM, knowledge base, behaviour tree executor, the
# Exploration tree, and (in the foreground) keyboard teleop.
#
# Usage (from final/src): ./tiago_the_explorer/scripts/run_all.sh [--build] [--build-all] [--tree NAME] [--no-teleop] [--settle SECONDS]
#   --build       colcon build behaviortree_ros2 + tiago_the_explorer first
#   --build-all   colcon build the whole workspace first
#   --tree NAME   behaviour tree to start: Exploration (default) or FetchPlate (find the table by its
#                 colour, drive to it and pick up the bowl; also starts MoveIt and skips teleop)
#   --no-teleop   do not start keyboard teleop; just keep the stack running until Ctrl+C
#   --settle N    extra seconds to wait after Gazebo is up for Nav2/SLAM (default 25)
#
# Ctrl+C (or quitting teleop with Ctrl+C) stops everything this script started.
# Needs a MongoDB reachable on localhost:27017 (with --network=host, a host mongod works).

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# scripts/ -> tiago_the_explorer/ -> workspace root (final/src: holds the packages plus build/, install/, log/)
WS="${WS:-$(cd "$SCRIPT_DIR/../.." && pwd)}"
KB_TEST_DIR="$WS/ssy236-dependencies/kb_interface/test"
LOG_DIR="$WS/log/tiago_run/$(date +%Y%m%d_%H%M%S)"
IMAGE_DIR="$WS/camera_images"

BUILD=""
TELEOP=1
SETTLE=25
TREE=Exploration
while [[ $# -gt 0 ]]; do
    case "$1" in
        --build) BUILD="selected" ;;
        --build-all) BUILD="all" ;;
        --tree) TREE="$2"; shift ;;
        --no-teleop) TELEOP=0 ;;
        --settle) SETTLE="$2"; shift ;;
        -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
        *) echo "Unknown argument: $1" >&2; exit 1 ;;
    esac
    shift
done

say() { printf '\033[1;36m[run_all]\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m[run_all] %s\033[0m\n' "$*" >&2; exit 1; }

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
        colcon build --packages-select behaviortree_ros2 tiago_the_explorer || die "Build failed"
    fi
    source_ros
fi
ros2 pkg prefix tiago_the_explorer >/dev/null 2>&1 \
    || die "tiago_the_explorer not found. Build first: scripts/run_all.sh --build"

MOVEIT=False
if [[ "$TREE" == "FetchPlate" ]]; then MOVEIT=True; TELEOP=0; fi

# --- Pre-flight --------------------------------------------------------------------------------
if ! (exec 3<>/dev/tcp/127.0.0.1/27017) 2>/dev/null; then
    die "MongoDB is not reachable on localhost:27017. Start it on the host (systemctl --user start mongod.service) or in a container, then re-run."
fi

mkdir -p "$LOG_DIR" "$IMAGE_DIR"
# The tree saves camera images to /tmp/tiago_camera; point that at the workspace (bind-mounted
# from the host) so the images can be opened on the host too.
if [[ -e /tmp/tiago_camera && ! -L /tmp/tiago_camera ]]; then
    say "/tmp/tiago_camera exists and is not a symlink; leaving it (images will stay in /tmp)"
else
    ln -sfn "$IMAGE_DIR" /tmp/tiago_camera
fi

say "Stopping any stale Gazebo processes"
pkill -9 -x gzserver 2>/dev/null || true
pkill -9 -x gzclient 2>/dev/null || true

say "Clearing the knowledge base"
python3 "$KB_TEST_DIR/clear_kb.py" || say "WARNING: could not clear the knowledge base"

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

# --- 1. Gazebo + TIAGo + Nav2 + SLAM -----------------------------------------------------------
start gazebo ros2 launch tiago_the_explorer tiago_gazebo.launch.py \
    is_public_sim:=True base_type:=omni_base world_name:=custom_world navigation:=True slam:=True moveit:=$MOVEIT
wait_for "Gazebo model states" 300 has_topic /gazebo/model_states
wait_for "TIAGo base controller" 300 has_topic /mobile_base_controller/cmd_vel_unstamped
say "Letting Nav2/SLAM settle for ${SETTLE}s"
sleep "$SETTLE"

# --- 2. Knowledge base -------------------------------------------------------------------------
start kb_interface ros2 launch kb_interface kb_interface.launch.py
wait_for "the knowledge base services" 120 has_service /kb/update_kb
start kb_debugger python3 "$KB_TEST_DIR/kb_state_debugger.py"

# --- 3. Behaviour tree executor + trigger the Exploration tree ---------------------------------
start tree_executor ros2 launch tiago_the_explorer tree_executor.launch.xml
wait_for "the behaviour tree action server" 180 has_action /behaviour_tree_server
start "tree_$TREE" ros2 action send_goal /behaviour_tree_server \
    btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: $TREE}"

say "Stack is up. Logs: $LOG_DIR   (e.g. tail -f $LOG_DIR/tree_executor.log, tail -f $LOG_DIR/kb_debugger.log)"
say "Camera image: $IMAGE_DIR/latest.png (also /tmp/tiago_camera/latest.png)"

# --- 4. Teleop in the foreground ---------------------------------------------------------------
if (( TELEOP )) && ros2 pkg prefix teleop_twist_keyboard >/dev/null 2>&1; then
    say "Teleop: drive to the bowl and the coke can ('z' slows down, 'k' stops). Ctrl+C stops everything."
    ros2 run teleop_twist_keyboard teleop_twist_keyboard \
        --ros-args -r cmd_vel:=/mobile_base_controller/cmd_vel_unstamped
else
    (( TELEOP )) && say "teleop_twist_keyboard is not installed (sudo apt install ros-humble-teleop-twist-keyboard); not starting teleop"
    say "Running without teleop. Press Ctrl+C to stop everything."
    while true; do sleep 3600; done
fi

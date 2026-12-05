#!/usr/bin/env bash
# One-time setup for SSY236 assignment 2: Gazebo Classic + TIAGo sim on ROS 2 Humble.
# Run with:  bash setup_gazebo.sh      (asks for your sudo password once)
set -euo pipefail

REPO_PKG="$(cd "$(dirname "$0")/world_perception" && pwd)"
WS="$HOME/ssy236_ws"

echo ">>> 1/4  Installing Gazebo Classic 11, gazebo_ros and the PAL TIAGo simulation"
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-tiago-simulation \
  ros-humble-omni-base-simulation \
  ros-humble-launch-pal \
  ros-humble-teleop-twist-keyboard \
  ros-humble-tf2-tools \
  python3-colcon-common-extensions

echo ">>> 2/4  Fetching the Gazebo models used by custom_world.world into ~/.gazebo/models"
# Gazebo Classic would otherwise try to download them from the (deprecated) online DB at startup.
MODELS_TMP="$(mktemp -d)"
git clone --depth 1 --filter=blob:none --sparse https://github.com/osrf/gazebo_models.git "$MODELS_TMP/gazebo_models"
git -C "$MODELS_TMP/gazebo_models" sparse-checkout set cafe_table beer bowl coke_can first_2015_trash_can
mkdir -p "$HOME/.gazebo/models"
for m in cafe_table beer bowl coke_can first_2015_trash_can; do
  rm -rf "$HOME/.gazebo/models/$m"
  cp -r "$MODELS_TMP/gazebo_models/$m" "$HOME/.gazebo/models/"
done
rm -rf "$MODELS_TMP"

echo ">>> 3/4  Creating workspace $WS (world_perception symlinked from the repo)"
mkdir -p "$WS/src"
ln -sfn "$REPO_PKG" "$WS/src/world_perception"

echo ">>> 4/4  Sourcing helper"
if ! grep -q "ssy236_ws/install/setup.bash" "$HOME/.bashrc"; then
  cat >> "$HOME/.bashrc" <<'EOF'

# SSY236
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
[ -f ~/ssy236_ws/install/setup.bash ] && source ~/ssy236_ws/install/setup.bash
EOF
fi

echo
echo "Done. Open a new terminal, then:"
echo "  cd $WS && colcon build --symlink-install"
echo "  ros2 launch world_perception tiago_gazebo.launch.py is_public_sim:=True base_type:=omni_base world_name:=custom_world"

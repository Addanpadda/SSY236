# TIAGo the Explorer — SSY236 Final Project

In order to avoid renaming references, the package is still called `tiago_the_explorer` from project 4. This README lives in `final/src`, the colcon workspace root; file paths below are relative to the `tiago_the_explorer/` package unless noted.

Exploration and autonomous patrolling Behaviour Tree implementation for TIAGo (`omni_base`) in ROS 2 Humble with Gazebo Classic, `slam_toolbox`, Nav2, BehaviorTree.CPP v4, and a MongoDB Knowledge Base.

## Build & Run

Everything runs inside the dev container (workspace root `/workspaces/ssy236/final/src`, the directory you run everything from). MongoDB must be running on the host (`systemctl --user start mongod.service`); the container uses host networking, so it is reachable on `localhost:27017`.

### One command

```bash
cd /workspaces/ssy236/final/src
./tiago_the_explorer/scripts/run_all.sh --build
```

This builds `behaviortree_ros2` and `tiago_the_explorer` (`--build-all` builds the whole workspace; omit the flag to skip building), clears the knowledge base, then starts Gazebo + Nav2 + SLAM, the knowledge base, the KB debugger, the tree executor, and the `Exploration` tree, waiting for each to be ready. It finishes by running keyboard teleop in the foreground (`--no-teleop` to skip it; `--settle N` changes the Nav2/SLAM wait from 25 s). Ctrl+C stops everything. Per-process logs are in `<workspace>/log/tiago_run/<timestamp>/` (e.g. `tail -f .../kb_debugger.log` to watch the knowledge base).

Camera images are written to `<workspace>/camera_images/latest.png` (the script links `/tmp/tiago_camera` to it), which is the same folder on the host.

### Manual (6 terminals)

```bash
# Build
cd /workspaces/ssy236/final/src
colcon build --packages-select behaviortree_ros2 tiago_the_explorer
source install/setup.bash
python3 ssy236-dependencies/kb_interface/test/clear_kb.py
```

Then open 6 terminals (sourcing `/workspaces/ssy236/final/src/install/setup.bash` in each):

1. `ros2 launch tiago_the_explorer tiago_gazebo.launch.py is_public_sim:=True base_type:=omni_base world_name:=custom_world navigation:=True slam:=True`
2. `ros2 launch kb_interface kb_interface.launch.py`
3. `python3 /workspaces/ssy236/final/src/ssy236-dependencies/kb_interface/test/kb_state_debugger.py`
4. `ros2 launch tiago_the_explorer tree_executor.launch.xml`
5. `ros2 run teleop_twist_keyboard teleop_twist_keyboard --remap cmd_vel:=/mobile_base_controller/cmd_vel_unstamped`
6. `ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: Exploration}"`

To view the camera image, open `/tmp/tiago_camera/latest.png` (written by the tree executor, so inside the container). With `run_all.sh` this is linked to `camera_images/latest.png` in the workspace, which is also visible on the host; when running manually, either `ln -s /workspaces/ssy236/final/src/camera_images /tmp/tiago_camera` first or use `docker cp`. Refreshing viewers such as `feh -R 1 latest.png` work well. If no image appears, check the topic name with `ros2 topic list | grep image` and the publisher QoS with `ros2 topic info -v /head_front_camera/rgb/image_raw` (the subscriber uses reliable QoS).

Drive TIAGo manually using Terminal 5 until both `bowl` and `coke_can` appear in Terminal 3, then press `k` (stop) and release the keyboard. TIAGo will switch to autonomous patrolling indefinitely.

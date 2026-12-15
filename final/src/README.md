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

### Fetch the plate

`./tiago_the_explorer/scripts/run_all.sh --tree FetchPlate` (adds MoveIt, skips teleop), or send the goal yourself with `ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: FetchPlate}"` on a stack launched with `moveit:=True`. The `FetchPlate` tree in `behaviour_trees/exploration_tree.xml` runs two behaviours in order:

1. `ApproachColorBehaviour`: if the table colour is not in the camera image, rotate on the spot; if it is, steer to keep it centred and drive forward; stop once the robot is `stop_distance` (default 1.00 m, slowing down over the last 0.3 m; `AlignToTableBehaviour` then moves it closer to an edge) from the bowl. The camera only finds and steers towards the colour: the distance comes from `/gazebo/model_states`, because the table top leaves the bottom of the image when the robot is close, so the colour coverage cannot tell when it has arrived. The colour is the light-wood table top measured from `train.png` (hue 35-48 deg, saturation 0.40-0.68, value 0.45-0.72); it matches `train.png` and does not match the bookshelf or the other table. Fails after `timeout_s` (120 s).
2. `AlignToTableBehaviour`: circles the table (using Gazebo poses) to the middle of its nearest edge and faces the centre, `standoff` (0.83 m in the tree, node default 0.75 m) from the table centre. A corner of the 0.9 m table sticks out 0.65 m from its centre but an edge only 0.46 m, so from an edge the robot can stand close enough to reach the bowl without its torso hitting the table.
3. `PickBowlBehaviour`: takes the bowl's position from `/gazebo/model_states` and catches its near rim from the side, with MoveIt moving the arm and the gripper controller closing the fingers: open the gripper, put the hand in front of the rim at table height pointing forward with the fingers closing vertically (the lower finger goes under the flared rim, the upper one over it), move straight in, close, lift. The gripper only opens about 9 cm and the bowl is about twice as wide, so it grips the rim, not the bowl. It holds the base at its starting pose with a feedback controller during the pick (the base creeps forward at about 2 cm/s if it is only commanded zero velocity), re-reads the bowl and table poses before every arm move (and warns if the base has drifted), retries a move that fails during execution once, adds the table top to MoveIt as an obstacle, and checks at the end that the bowl really rose (otherwise it reports failure). Needs the stack launched with `moveit:=True`.

While it runs the tree saves two camera images: `camera_images/latest.png` shows what the colour detector sees (matching pixels tinted magenta, bounding box in green, the steering target as a white line) and `camera_images/raw.png` is the plain image. View them with `feh -R 1 camera_images/latest.png`. The annotated image is also published on `/table_detection/image` (for RViz). Everything is a port on the node in the tree XML. The values to tune on the robot are `stop_distance` (how close it stops), `grasp_height` / `rim_offset` / `approach_distance` / `insert_depth` (the hand goes in front of the near rim at table height, fingers closing vertically, then slides straight in over the rim along a Cartesian path, closes and lifts straight up), the grasp orientation (`grasp_roll/pitch/yaw`, default: pointing forward with the fingers closing vertically; use `grasp_roll` -1.5708 if MoveIt only finds the other way up), `orientation_tolerance` (allowed hand tilt, small so the fingertips do not swing sideways), `head_tilt` on the align node (head pitch so the camera sees the table centre), `table_name` / `table_size` for the table obstacle and the gripper joint positions.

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

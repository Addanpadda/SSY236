# TIAGo the Explorer — SSY236 Assignment 4

Exploration and autonomous patrolling Behaviour Tree implementation for TIAGo (`omni_base`) in ROS 2 Humble with Gazebo Classic, `slam_toolbox`, Nav2, BehaviorTree.CPP v4, and a MongoDB Knowledge Base.

## AI Use Disclosure

- **Tool & Model:** Antigravity IDE (https://antigravity.google/) with **Gemini 4 Neon** (code generation, Nav2/SLAM configuration, debugging).
- **Author's Own Implementation (`TODO` sections):** All implementation sections marked with `// TODO:` / `# TODO:` / `<!-- TODO:`:
  - `src/symbol_library.cpp` (`on`, `leftOf`, `rightOf` predicates)
  - `src/behaviours/calculate_symbol_values_behaviour.cpp` (Assignment 3 adaptation)
  - `src/behaviours/update_kb_behaviour.cpp`
  - `src/behaviours/check_exploration_done_behaviour.cpp`
  - `src/behaviours/store_object_poses_behaviour.cpp`
  - `behaviour_trees/exploration_tree.xml` 
  - `CMakeLists.txt` 
- **Verification & Testing:** All work and verification in **RViz** and **Gazebo**, as well as ROS 2 console output checks, Knowledge Base debugger inspection, and `teleop_twist_keyboard` testing, were performed and verified by us.
- **Files Created with Antigravity Gemini 4 Neon or Carbon** (each marked with a header comment. Checked and revised by Savinjith Walisadeera):
  - `include/tiago_the_explorer/behaviours/select_next_object_behaviour.hpp`
  - `src/behaviours/select_next_object_behaviour.cpp`
  - `include/tiago_the_explorer/behaviours/get_object_pose_behaviour.hpp`
  - `src/behaviours/get_object_pose_behaviour.cpp`
  - `include/tiago_the_explorer/behaviours/send_navigation_goal_behaviour.hpp`
  - `src/behaviours/send_navigation_goal_behaviour.cpp`
  - `include/tiago_the_explorer/behaviours/check_goal_reached_behaviour.hpp`
  - `src/behaviours/check_goal_reached_behaviour.cpp`
  - `src/scan_3d_projector.cpp`
  - `config/nav_public_sim_3d.yaml`
  - `launch/navigation_public_sim.launch.py`
  - `terminal_commands.txt`
- **Existing Files Modified with AI Assistance (for autonomous patrolling, 3D obstacle projection, and arena limits):**
  - `behaviour_trees/exploration_tree.xml` (patrolling timeout/tolerance & comments)
  - `CMakeLists.txt` (`nav_msgs`/`nav2_msgs`/`rclcpp_action`/`sensor_msgs` dependencies and `scan_3d_projector` target)
  - `package.xml` (added `nav_msgs`, `nav2_msgs`, `rclcpp_action`, `sensor_msgs` dependencies)
  - `launch/tiago_gazebo.launch.py` (pointing public-sim navigation launch to `tiago_the_explorer`)
  - `src/behaviours/calculate_symbol_values_behaviour.cpp` (added `found(Object=<name>)=true` fluent emission and `ground_plane`/`tiago` filtering)
  - `src/behaviours/store_object_poses_behaviour.cpp` (TF lookup retries, sim timestamp alignment, and object-facing proxy orientation)

We acknowledge that an extensive amount of code and configuration was generated to support autonomous patrolling, 3D stationary-object occupancy projection, and patrolling area bounds.

## Demo Video

- YouTube link: `https://www.youtube.com/watch?v=iTgVNoJ8GaYs`

## Implemented Assignment Components

- **Prerequisites (Assignment 3 adaptation):**
  - `src/symbol_library.cpp`: Implements `on`, `leftOf`, and `rightOf` predicates on `tiago_the_explorer::msg::Object`.
  - `src/behaviours/calculate_symbol_values_behaviour.cpp`: Evaluates spatial predicates and emits `found(Object=<name>)=true` for discovered objects.
  - `src/behaviours/update_kb_behaviour.cpp`: Inserts scene symbols into MongoDB via `/kb/update_kb`.
- **Task 1 — Exploration Completion Check (`check_exploration_done_behaviour.cpp`):**
  - Queries `/kb/get_fluent_assertions` (`name = ""`) and returns `SUCCESS` once all target objects (`bowl;coke_can`) are present in the knowledge base, otherwise `FAILURE`.
- **Task 2 — Store Proxy Object Poses (`store_object_poses_behaviour.cpp`):**
  - Broadcasts TIAGo's current `map -> base_link` position (oriented toward each visible object) as `map -> <object_name>` proxy transforms so Nav2 navigates to reachable positions beside each object.
- **Tasks 3–5 — Patrolling Subtree, Behaviours & Plugins:**
  - `behaviour_trees/exploration_tree.xml`: Runs manual teleop exploration + KB/TF updates until `bowl` and `coke_can` are found, then switches autonomously to the continuous patrolling subtree.
  - `select_next_object_behaviour`: Round-robin selection across `bowl`, `coke_can`, and any additional objects visited during exploration, caching discovered `map -> <object>` poses and skipping colocated targets.
  - `get_object_pose_behaviour`: Looks up/caches `map -> <object>` proxy poses, enforces start-distance arena bounds, and snaps goals to safe, low-cost occupancy-grid cells.
  - `send_navigation_goal_behaviour`: Publishes `geometry_msgs/msg/PoseStamped` goals on `/goal_pose`.
  - `check_goal_reached_behaviour`: `StatefulActionNode` arrival monitor (`distance_tolerance_m = 0.40 m`) with a 200 ms wakeup timer and `/navigate_to_pose` goal cancellation on arrival.
  - All 11 BehaviourTree plugins are registered in `CMakeLists.txt` and installed to `lib/tiago_the_explorer` and `share/tiago_the_explorer/bt_plugins`.
- **3D Stationary Object Occupancy & Arena Limits (`scan_3d_projector.cpp`, `config/nav_public_sim_3d.yaml`, `launch/navigation_public_sim.launch.py`):**
  - Projects the full 3D collision footprints of all stationary furniture (`cafe_table`, `bookshelf`, `table`, `first_2015_trash_can`) and virtual arena perimeter walls (`[-3.2, 5.6] x [-4.4, 2.8]`, `max_distance_from_start_m = 6.0 m`) into `/scan_front_3d`, `/scan_rear_3d`, and `/scan_360_3d` for `slam_toolbox`, `global_costmap`, and `local_costmap`, with `ObstacleFootprint` enabled in DWB and a soft teleop boundary guard.

## Build & Run

```bash
# Build
cd ~/ssy236_ws
colcon build --packages-select tiago_the_explorer
source ~/ssy236_ws/install/setup.bash
python3 ~/ssy236_ws/src/kb_interface/test/clear_kb.py
```

Then open 6 terminals (sourcing `~/ssy236_ws/install/setup.bash` in each):

1. `ros2 launch tiago_the_explorer tiago_gazebo.launch.py is_public_sim:=True base_type:=omni_base world_name:=custom_world navigation:=True slam:=True`
2. `ros2 launch kb_interface kb_interface.launch.py`
3. `python3 ~/ssy236_ws/src/kb_interface/test/kb_state_debugger.py`
4. `ros2 launch tiago_the_explorer tree_executor.launch.xml`
5. `ros2 run teleop_twist_keyboard teleop_twist_keyboard --remap cmd_vel:=/mobile_base_controller/cmd_vel_unstamped`
6. `ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: Exploration}"`

Drive TIAGo manually using Terminal 5 until both `bowl` and `coke_can` appear in Terminal 3, then press `k` (stop) and release the keyboard. TIAGo will switch to autonomous patrolling indefinitely.

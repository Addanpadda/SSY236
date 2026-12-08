# TIAGo the Explorer — SSY236 Assignment 4

Exploration and autonomous patrolling Behaviour Tree implementation for TIAGo (`omni_base`) in ROS 2 Humble with Gazebo Classic, `slam_toolbox`, Nav2, BehaviorTree.CPP v4, and a MongoDB Knowledge Base.

The code written to do the autonomous patrolling with a limits on the patrolling area and the decision tree associated with the bonus task was written with an antigravity agentic harness. The functions and work have been verified in RViz and Gazebo. The ROS2 console outputs, debugger and teleop keyboard have also been verified by us. To solve this assignment excessive amount of code files and lines have been written and we acknoledge this. 

Link to Antigravity IDE:
https://antigravity.google/ 

## Demo Video

- YouTube link: `<ADD_YOUR_YOUTUBE_LINK_HERE>`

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

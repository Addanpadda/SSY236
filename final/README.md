# SSY236 Final Project: Autonomous Decision-Making (`world_symbolic_perception`)

ROS 2 Humble implementation for the **SSY236 Final Project: Autonomous Decision-Making** on the TIAGo (`omni_base`) robot in Gazebo Classic. The package combines:

- **T01 — Symbolic Reasoning & Ontology:** A Protégé OWL ontology (`ontology/robot_environment.owl`), a SWI-Prolog inference engine (`prolog/environment_inference.pl`), and a live ROS 2 runtime inference node (`scripts/prolog_inference_node.py`) connected to the MongoDB Knowledge Base (`kb_interface`).
- **T02 — Machine Learning & Evaluation:** A `scikit-learn` Decision Tree classifier (`learning/train_table_classifier.py`) trained on labelled HSV camera pixels to detect the cafe table top, evaluated with held-out-image confusion matrices and exported to C++ (`include/world_symbolic_perception/table_tree.hpp`).
- **T03 — Perception–Action Loop:** A real-time camera perception and visual-servoing Behaviour Tree (`GoToTable` via `ApproachColorBehaviour` and `color_detector.hpp`) using `/head_front_camera/rgb/image_raw` to locate and approach the cafe table while publishing annotated detection images on `/table_detection/image`.

---

## Demo Video

- **YouTube Link:** `<INSERT_YOUTUBE_VIDEO_LINK_HERE>`

---

## AI Use Disclosure

Parts of the code, configuration, and documentation in this project were generated with the assistance of the following AI coding tools and models, and were subsequently checked, tested, and revised by the authors:

- **Antigravity (Gemini 4 Neon):**
  - Antigravity product page: [https://antigravity.google/](https://antigravity.google/)
- **Claude Code (Opus 5.5):**
  - Claude Code product page: [https://claude.ai/product/claude-code](https://claude.ai/product/claude-code)

Files modified or created with AI assistance include header comments where applicable (e.g., `prolog/environment_inference.pl`). All of the AI generated files have been revised and checked and include a date for with this.

---

## Building the Workspace

```bash
source /opt/ros/humble/setup.bash
cd <YOUR_ROS2_WS>   # e.g., ~/ssy236_ws or final/src

# Ensure the BehaviorTree plugin directory referenced by tree_config.yaml exists
mkdir -p install/behaviortree_cpp/share/behaviortree_cpp/bt_plugins

# Build (add --packages-select behaviortree_ros2 world_symbolic_perception if deps are already built)
colcon build --packages-select world_symbolic_perception
source install/setup.bash
```

*(If building from scratch in a clean workspace containing all dependency packages, run `colcon build` without `--packages-select`.)*

---

## Testing & Verification

### T01 — Protégé Ontology, Prolog Predicates & Runtime Inference

#### 1. Verify the Ontology & Prolog Predicates Standalone (T01.1 & T01.2)

`environment_inference.pl` automatically loads `ontology/robot_environment.owl` (supporting both **OWL/XML** and **RDF/XML** exports from Protégé):

```bash
swipl -q -s "$(ros2 pkg prefix world_symbolic_perception)/share/world_symbolic_perception/prolog/environment_inference.pl" \
  -g "load_environment_ontology,
      findall(C, subclass_of(C, 'EnvironmentEntity'), Cs), writeln(subclasses=Cs),
      findall(O-S, object_on(O, S), Ons), writeln(object_on=Ons),
      findall(B-Sh, book_in_bookshelf(B, Sh), Books), writeln(book_in_bookshelf=Books),
      findall(D-W, decoration_on_wall(D, W), Decs), writeln(decoration_on_wall=Decs),
      findall(R-W, room_wall(R, W), Walls), writeln(room_wall=Walls),
      findall(O1-O2, spatially_adjacent(O1, O2), Adj), writeln(spatially_adjacent=Adj),
      findall(Obj, can_robot_manipulate(tiago, Obj), Manip), writeln(can_robot_manipulate=Manip),
      halt(0)." \
  -t "halt(1)"
```

Expected output:
- 19 subclasses under `EnvironmentEntity` across 5 hierarchy levels
- `object_on`: `beer` on `table`, `coke_can` on `table`, `bowl` on `cafe_table`
- `book_in_bookshelf`: `book_1` and `book_2` in `bookshelf`
- `decoration_on_wall`: `painting` mounted on `wall_west`
- `room_wall`: `wall_north`, `wall_south`, `wall_east`, `wall_west` surrounding `main_room`
- `spatially_adjacent`: `book_1`/`book_2` and `coke_can`/`beer`
- `can_robot_manipulate`: `beer`, `coke_can`, `bowl`, `book_1`, `book_2` (excluding stationary furniture/walls)

#### 2. Verify Live Runtime Inference in Gazebo + MongoDB KB (T01.3)

First, ensure MongoDB is running and clear any stale entries from the Knowledge Base:

```bash
python3 <PATH_TO_KB_INTERFACE>/test/clear_kb.py
```

Open separate terminals (sourcing `/opt/ros/humble/setup.bash` and `<YOUR_ROS2_WS>/install/setup.bash` in each):

1. **Terminal 1 — Gazebo + TIAGo:**
   ```bash
   ros2 launch world_symbolic_perception tiago_gazebo.launch.py \
     is_public_sim:=True base_type:=omni_base world_name:=custom_world
   ```
2. **Terminal 2 — Knowledge Base Interface:**
   ```bash
   ros2 launch kb_interface kb_interface.launch.py
   ```
3. **Terminal 3 — Knowledge Base Debugger (to observe live assertions & inferred fluents):**
   ```bash
   python3 <PATH_TO_KB_INTERFACE>/test/kb_state_debugger.py
   ```
4. **Terminal 4 — Behaviour Tree Executor:**
   ```bash
   ros2 launch world_symbolic_perception tree_executor.launch.xml
   ```
5. **Terminal 5 — Prolog Runtime Inference Node (T01.3):**
   ```bash
   ros2 launch world_symbolic_perception prolog_inference.launch.py
   ```
   Verify startup log reports `SWI-Prolog ontology inference engine ready (format=..., triples=...)`.
6. **Terminal 6 — Start the `WorldPerception` Behaviour Tree:**
   ```bash
   ros2 action send_goal /behaviour_tree_server \
     btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: WorldPerception}"
   ```
7. **Terminal 7 — Move TIAGo near objects & inspect inferred knowledge:**
   At spawn `(0, 0)`, objects are >1.5 m away (`cafe_table` ~1.9 m, `bookshelf` ~2.3 m, `table` ~3.6 m). Drive TIAGo close to `cafe_table` or `table` using teleop:
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard \
     --remap cmd_vel:=/mobile_base_controller/cmd_vel_unstamped
   ```
   In another terminal, echo the live Prolog inferences:
   ```bash
   ros2 topic echo /prolog_inference/inferred_knowledge
   ```

As TIAGo approaches the tables, `WorldPerception` inserts observed spatial relations (`on`, `leftOf`, `rightOf`) into MongoDB, and `prolog_inference_node` infers and writes back new runtime knowledge:
- `inferred_object_category` (`MovableObject` / `StationaryObject`)
- `inferred_in_room` (`main_room`)
- `inferred_same_surface` (e.g., `beer` and `coke_can` on `table`)
- `inferred_class_on_surface` (e.g., `BeverageContainer` → `Table`, `Dishware` → `Table`)
- `inferred_reachable_movable` (movable objects currently within `proximity_threshold_m = 1.5 m` of `tiago`)

---

### T02 — Decision Tree Learning & Evaluation

To reproduce the Decision Tree training, held-out-image cross-validation, confusion matrices, and C++ header generation (`include/world_symbolic_perception/table_tree.hpp`):

```bash
cd <YOUR_ROS2_WS>/world_symbolic_perception/learning   # or src/world_symbolic_perception/learning
python3 -m venv .venv
.venv/bin/pip install numpy pillow scikit-learn matplotlib
.venv/bin/python train_table_classifier.py
```

This generates:
- `learning/results/metrics.md` — per-fold and pooled confusion matrices, accuracy, precision, recall, F1, image-level detection results, and comparison against the hand-tuned HSV baseline.
- `learning/results/confusion_matrices.png`, `tree.png`, `tree.txt`, `masks.png`.
- `include/world_symbolic_perception/table_tree.hpp` — compiled into `ApproachColorBehaviour` (`use_learned_classifier` defaults to `true`). Rebuild the ROS 2 package after retraining.

See [learning/README.md](learning/README.md) for full details on the dataset, labels, evaluation protocol, and limitations.

---

### T03 — Camera Perception & Autonomous Table Approach (`GoToTable`)

#### Option A — Single-Command Launcher (`run_all.sh`)

From `final/src`:

```bash
./world_symbolic_perception/scripts/run_all.sh --build --tree GoToTable
```

This builds `behaviortree_ros2` and `world_symbolic_perception`, launches Gazebo + TIAGo in `custom_world`, starts `tree_executor`, and sends the `GoToTable` action goal.

#### Option B — Manual Multi-Terminal Launch

In separate terminals (sourcing `/opt/ros/humble/setup.bash` and `<YOUR_ROS2_WS>/install/setup.bash`):

1. **Terminal 1 — Gazebo + TIAGo:**
   ```bash
   ros2 launch world_symbolic_perception tiago_gazebo.launch.py \
     is_public_sim:=True base_type:=omni_base world_name:=custom_world
   ```
2. **Terminal 2 — Behaviour Tree Executor:**
   ```bash
   ros2 launch world_symbolic_perception tree_executor.launch.xml
   ```
3. **Terminal 3 — Trigger `GoToTable`:**
   ```bash
   ros2 action send_goal /behaviour_tree_server \
     btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: GoToTable}"
   ```
4. **Terminal 4 (Optional) — View Live Table Detection Image:**
   ```bash
   ros2 run rqt_image_view rqt_image_view /table_detection/image
   ```

Expected behaviour: TIAGo rotates in place until the learned Decision Tree (`table_tree::is_table`) detects the cafe table top in `/head_front_camera/rgb/image_raw`, steers to keep the detected region centred, drives toward the cafe table, and stops cleanly within `stop_distance = 1.00 m` of `bowl` (returning `SUCCESS`).

---

## Troubleshooting

- **MongoDB connection error:** Ensure `mongod` is listening on `127.0.0.1:27017` before launching `kb_interface` or `--tree WorldPerception`.
- **`bt_plugins` directory missing at startup:** Create `install/behaviortree_cpp/share/behaviortree_cpp/bt_plugins` inside your workspace before running `tree_executor`.
- **Stale Gazebo processes:** If Gazebo fails to restart cleanly, run `pkill -9 -x gzserver; pkill -9 -x gzclient` before relaunching.
- **Custom `.owl` ontology path:** Override the ontology path when launching T01 via:
  ```bash
  ros2 launch world_symbolic_perception prolog_inference.launch.py ontology_file:=/path/to/your.owl
  ```

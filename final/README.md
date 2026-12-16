# SSY236 Final Project: Autonomous Decision-Making (`world_symbolic_perception`)

ROS 2 Humble implementation for the **SSY236 Final Project: Autonomous Decision-Making** on the TIAGo (`omni_base`) robot in Gazebo Classic. The package combines:

- **T01 — Symbolic Reasoning & Ontology:** A Protégé OWL ontology (`ontology/robot_environment.owl`), a SWI-Prolog inference engine (`prolog/environment_inference.pl`), and a live ROS 2 runtime inference node (`scripts/prolog_inference_node.py`) connected to the MongoDB Knowledge Base (`kb_interface`).
- **T02 — Machine Learning & Evaluation:** An online learning node (`scripts/table_learning_node.py`) that labels the head camera's pixels itself (depth + Gazebo ground truth), learns a `scikit-learn` Decision Tree that recognises the cafe table top from pixel colour while the robot runs, and publishes its decisions on `/table_learning/detection`. It evaluates itself with test-then-train (prequential) confusion matrices against the hand-tuned colour range.
- **T03 — Perception–Action Loop:** A real-time camera perception and visual-servoing Behaviour Tree (`GoToTable` via `ApproachColorBehaviour` and `color_detector.hpp`) using `/head_front_camera/rgb/image_raw` to locate and approach the cafe table while publishing annotated detection images on `/table_detection/image`.

---

## Demo Video

- **YouTube Link:** [https://youtu.be/Z0-JhP_DIX8](https://youtu.be/Z0-JhP_DIX8)

---

## AI Use Disclosure

Parts of the code, configuration, and documentation in this project were generated with the assistance of the following AI coding tools and models, and were subsequently checked, tested, and revised by the authors:

- **Antigravity (Gemini 4 Neon):**
  - Antigravity product page: [https://antigravity.google/](https://antigravity.google/)
- **Claude Code (Opus 5.5):**
  - Claude Code product page: [https://claude.ai/product/claude-code](https://claude.ai/product/claude-code)

Files modified or created with AI assistance include header comments where applicable (e.g., `prolog/environment_inference.pl`). All of the AI generated files have been revised and checked and include a date for with this.

---

## Dependencies

The devcontainer (`.devcontainer/Dockerfile`, based on `osrf/ros:humble-desktop`) installs everything below except where noted. Rebuild it (**Dev Containers: Rebuild Container**) after the Dockerfile changes.

**ROS 2 Humble packages (apt)**

| Package | Used for |
|---|---|
| `ros-humble-tiago-simulation`, `ros-humble-omni-base-gazebo`, `ros-humble-pal-gazebo-worlds`, `ros-humble-launch-pal` | TIAGo (`omni_base`) in Gazebo Classic |
| `ros-humble-gazebo-ros-pkgs`, `ros-humble-gazebo-msgs` | Gazebo–ROS bridge, `/gazebo/model_states` |
| `ros-humble-behaviortree-cpp` | BehaviorTree.CPP v4, needed to build `behaviortree_ros2` |
| `ros-humble-vision-msgs` | bounding boxes from `gazebo_bbox_plugin` |
| `ros-humble-tf2-tools` | TF debugging |
| `python3-colcon-common-extensions` | building the workspace |
| `ros-humble-teleop-twist-keyboard`, `ros-humble-rqt-image-view` | driving TIAGo by hand, viewing camera images (part of `humble-desktop`) |

**Python (apt)**

| Package | Used for |
|---|---|
| `python3-sklearn`, `python3-numpy`, `python3-matplotlib` | T02 table learning node (decision tree, evaluation plots) |
| `python3-pymongo`, `python3-termcolor` | `kb_interface` (T01 knowledge base) |

**Not installed by the devcontainer**

| Dependency | Used for |
|---|---|
| SWI-Prolog (`swipl`, e.g. `apt install swi-prolog-nox`) | T01 Prolog inference (`prolog_inference_node.py`) |
| MongoDB on `127.0.0.1:27017` (e.g. `docker run -d -p 27017:27017 mongo:6`) | T01 knowledge base, `WorldPerception` tree |

**Source packages in this workspace (`final/src`)**: `BehaviorTree.ROS2` (`behaviortree_ros2`, `btcpp_ros2_interfaces`, `btcpp_ros2_samples`), `ssy236-dependencies` (`gazebo_bbox_plugin`, `kb_interface`, `robot_swiss_knife_msgs`) and `world_symbolic_perception`.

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

### T02 — Online Decision Tree Learning & Evaluation

#### 1. The problem

The `GoToTable` tree drives TIAGo to the light-wood cafe table. To do that the robot must find the table in its head camera image: for each pixel, decide from its colour (hue, saturation, value) whether it is the table top or something else (floor, walls, the other table, the bowl, the bookshelf...). The fraction of table pixels and their mean horizontal position tell the robot whether the table is in view and which way to steer. A hand-tuned colour range has to be re-tuned for every world and lighting condition. Instead, the robot **learns** the classifier from its own camera while it runs.

#### 2. The learning node (`scripts/table_learning_node.py`)

| | |
|---|---|
| **Observations** | head camera RGB + depth image, camera intrinsics, TF base → camera, robot pose and the table's 3D bounding box from Gazebo |
| **Labels (self-supervised)** | about once a second the node back-projects the sampled pixels with their depth into the world. A pixel whose 3D point lies on the table-top surface (inside the table's box in x/y, within 2 cm of its top height) is *table*. Points near the edge of the top, or just above or below it, are left unlabelled. Everything else is *other*. Gazebo's ground truth is the teacher, so nobody has to draw labels by hand. |
| **Learning** | the pixel colours go into a sample store (one reservoir per class, up to 50 000 samples each, so old and new views are both kept). Every 3 labelled frames the node refits a **decision tree** (scikit-learn, depth ≤ 4, balanced class weights) |
| **Decision** | for every camera image the current tree classifies the pixels. The node publishes `/table_learning/detection` (`msg/TableDetection.msg`: model ready, table visible, area, horizontal offset) |
| **Acting on it** | `ApproachColorBehaviour` steers with these detections. Until the first model is ready it keeps rotating, which is how the node gets to see the table. If the node is not running, the behaviour falls back to the hand-tuned colour range |

`/table_learning/image` shows what the node sees: magenta = predicted table, green dots = pixels labelled *table*, yellow dots = not labelled.

#### 3. Evaluation

The node scores itself **test-then-train** (prequential evaluation, the usual method for online learning). Every labelled frame is first classified by the current tree, which has never seen that frame, and only then added to the training data. It keeps running confusion matrices for the learned tree and, on the same pixels, for the hand-tuned colour range (the baseline), plus accuracy, precision, recall and F1. The results are:

- published as JSON on `/table_learning/metrics` after every labelled frame
- written to [`src/world_symbolic_perception/results/table_learning/`](src/world_symbolic_perception/results/table_learning/) in this repo when started by `run_all.sh` (launch argument `output_dir`; default `~/.ros/table_learning/`) after every retraining and on shutdown. Each run replaces the previous run's files: `online_metrics.md`, `confusion_matrices.png`, `learning_curve.png` (F1 over the last 5 frames vs. frame number), `tree.txt` (the current tree), `online_metrics.json` (per-frame counts) and `dataset.npz` (the sample store)

Because the table covers only a few percent of the image, accuracy is always close to 1. Look at precision, recall and F1, which ignore the huge "true other" cell.

Confusion matrices from the latest committed run (left: the learned tree, right: the hand-tuned colour range on the same pixels; colour = share of the true class). The exact numbers are in [`online_metrics.md`](src/world_symbolic_perception/results/table_learning/online_metrics.md), the F1 over time in [`learning_curve.png`](src/world_symbolic_perception/results/table_learning/learning_curve.png):

![Online confusion matrices of the table learning node](src/world_symbolic_perception/results/table_learning/confusion_matrices.png)

#### Running it

The learning node is started together with `GoToTable` by `run_all.sh` (see T03). On its own, next to a running simulation:

```bash
# from final/src; output_dir keeps the results in the repo
ros2 launch world_symbolic_perception table_learning.launch.py \
  output_dir:=$PWD/world_symbolic_perception/results/table_learning [load_dataset:=true]
```

`load_dataset:=true` starts from the samples a previous run saved, so the robot keeps learning across runs.

#### Limits

- Consecutive frames look alike (and once the robot has arrived it sees the same view over and over), so the prequential numbers are optimistic. Moving the robot around more gives a fairer picture.
- The labels need Gazebo's ground truth (the robot's pose and the table's bounding box), so this self-supervision works in simulation only. On a real robot the labels would have to come from somewhere else, e.g. a map with the table's position plus localisation.
- Colour alone cannot tell apart two objects of the same colour. The tree only works because nothing else in this world has the table top's colour.

---

### T03 — Camera Perception & Autonomous Table Approach (`GoToTable`)

#### Option A — Single-Command Launcher (`run_all.sh`)

From `final/src`:

```bash
./world_symbolic_perception/scripts/run_all.sh --build --tree GoToTable
```

This builds `behaviortree_ros2` and `world_symbolic_perception`, launches Gazebo + TIAGo in `custom_world`, starts the table learning node (T02) and `tree_executor`, and sends the `GoToTable` action goal. Use `--build-all` the first time in a fresh workspace.

#### Option B — Manual Multi-Terminal Launch

In separate terminals (sourcing `/opt/ros/humble/setup.bash` and `<YOUR_ROS2_WS>/install/setup.bash`):

1. **Terminal 1 — Gazebo + TIAGo:**
   ```bash
   ros2 launch world_symbolic_perception tiago_gazebo.launch.py \
     is_public_sim:=True base_type:=omni_base world_name:=custom_world
   ```
2. **Terminal 2 — Table Learning Node (T02):**
   ```bash
   ros2 launch world_symbolic_perception table_learning.launch.py \
     output_dir:=<YOUR_ROS2_WS>/world_symbolic_perception/results/table_learning
   ```
3. **Terminal 3 — Behaviour Tree Executor:**
   ```bash
   ros2 launch world_symbolic_perception tree_executor.launch.xml
   ```
4. **Terminal 4 — Trigger `GoToTable`:**
   ```bash
   ros2 action send_goal /behaviour_tree_server \
     btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: GoToTable}"
   ```
5. **Terminal 5 (Optional) — View what the learning node sees:**
   ```bash
   ros2 run rqt_image_view rqt_image_view /table_learning/image
   ```

Expected behaviour: TIAGo rotates in place while the learning node has no model yet (`Finding the table with: learning node (no model yet: searching to learn)`). Once the table has been in view, the node trains its first decision tree, and TIAGo steers to keep the detected table top centred, drives toward the cafe table, and stops within `stop_distance = 1.00 m` of `bowl` (returning `SUCCESS`). The node keeps retraining during the approach.

---

## Troubleshooting

- **MongoDB connection error:** Ensure `mongod` is listening on `127.0.0.1:27017` before launching `kb_interface` or `--tree WorldPerception`.
- **`behaviortree_cpp` not found when building, or `No module named 'sklearn'` from the learning node:** the devcontainer was built from an older Dockerfile. Rebuild it (**Dev Containers: Rebuild Container**), see [Dependencies](#dependencies).
- **`bt_plugins` directory missing at startup:** Create `install/behaviortree_cpp/share/behaviortree_cpp/bt_plugins` inside your workspace before running `tree_executor`.
- **Stale Gazebo processes:** If Gazebo fails to restart cleanly, run `pkill -9 -x gzserver; pkill -9 -x gzclient` before relaunching.
- **Custom `.owl` ontology path:** Override the ontology path when launching T01 via:
  ```bash
  ros2 launch world_symbolic_perception prolog_inference.launch.py ontology_file:=/path/to/your.owl
  ```

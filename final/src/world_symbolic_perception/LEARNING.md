# T02: learning to recognise the table (online decision tree)

## 1. The problem

The `GoToTable` tree drives TIAGo to the light-wood cafe table. To do that the robot must find the table
in its head camera image: for each pixel, decide from its colour (hue, saturation, value) whether it is
the table top or something else (floor, walls, the other table, the bowl, the bookshelf...). The
fraction of table pixels and their mean horizontal position tell the robot whether the table is in view
and which way to steer.

A hand-written colour range does this poorly: it has to be tuned by hand for each world and lighting
condition. Instead, the robot **learns** the classifier from its own camera while it runs.

## 2. The learning node

`scripts/table_learning_node.py` (started by `launch/table_learning.launch.py`, and by
`scripts/run_all.sh` together with `GoToTable`):

| | |
|---|---|
| **Observations** | head camera RGB + depth image, camera intrinsics, TF base → camera, robot pose and the table's 3D bounding box from Gazebo |
| **Labels (self-supervised)** | about once a second the node back-projects the sampled pixels with their depth into the world. A pixel whose 3D point lies on the table-top surface (inside the table's box in x/y, within 2 cm of its top height) is *table*. Points near the edge of the top, or just above or below it, are left unlabelled. Everything else is *other*. Gazebo's ground truth is the teacher, so nobody has to draw labels by hand. |
| **Learning** | the pixel colours go into a sample store (one reservoir per class, up to 50 000 samples each, so old and new views are both kept). Every 3 labelled frames the node refits a **decision tree** (scikit-learn, depth ≤ 4, balanced class weights) |
| **Decision** | for every camera image the current tree classifies the pixels. The node publishes `/table_learning/detection` (`msg/TableDetection.msg`: model ready, table visible, area, horizontal offset) |
| **Acting on it** | `ApproachColorBehaviour` steers with these detections. Until the first model is ready it keeps rotating, which is how the node gets to see the table. If the node is not running, the behaviour falls back to a hand-tuned colour range |

`/table_learning/image` shows what the node sees: magenta = predicted table, green dots = pixels labelled
*table*, yellow dots = not labelled.

## 3. Evaluation

The node scores itself **test-then-train** (prequential evaluation, the usual method for online
learning). Every labelled frame is first classified by the current tree, which has never seen that
frame, and only then added to the training data. It keeps running confusion matrices for the learned
tree and, on the same pixels, for the hand-tuned colour range (the baseline), plus accuracy, precision,
recall and F1. The results are:

- published as JSON on `/table_learning/metrics` after every labelled frame
- written to `~/.ros/table_learning/` (launch argument `output_dir`) after every retraining and on shutdown:
  `online_metrics.md`, `confusion_matrices.png`, `learning_curve.png` (F1 over the last 5 frames vs.
  frame number), `tree.txt` (the current tree), `online_metrics.json` (per-frame counts) and `dataset.npz`
  (the sample store)

Because the table covers only a few percent of the image, accuracy is always close to 1. Look at
precision, recall and F1, which ignore the huge "true other" cell.

## Running it

```bash
# from final/src, inside the devcontainer (needs python3-sklearn, which the Dockerfile installs)
./world_symbolic_perception/scripts/run_all.sh --build --tree GoToTable
# or on its own, next to a running simulation:
ros2 launch world_symbolic_perception table_learning.launch.py [output_dir:=...] [load_dataset:=true]
```

`load_dataset:=true` starts from the samples a previous run saved, so the robot keeps learning across runs.

## Limits

- Consecutive frames look alike (and once the robot has arrived it sees the same view over and over),
  so the prequential numbers are optimistic. Moving the robot around more gives a fairer picture.
- The labels need Gazebo's ground truth (the robot's pose and the table's bounding box), so this
  self-supervision works in simulation only. On a real robot the labels would have to come from somewhere
  else, e.g. a map with the table's position plus localisation.
- Colour alone cannot tell apart two objects of the same colour. The tree only works because nothing
  else in this world has the table top's colour.

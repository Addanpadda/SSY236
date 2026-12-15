# T02: learning to recognise the table (decision tree)

**Problem.** From the colour of a single camera pixel, decide whether it is the top of the light-wood
cafe table (the robot's target) or something else (floor, sky, bookshelf, the other table, trash can).
`ApproachColorBehaviour` uses the result to find the table, steer towards it and drive up to it.

**What is learned.** A decision tree on (hue, saturation, value). It replaces the hue/sat/val range
that used to be written by hand from `train.png`. Labels are drawn by hand in `labels.py` (table-top
polygons in `train.png` / `train2.png`; every pixel of `book-shelf.png` / `other-table.png` is "not
table"; pixels around the table edge and the bowl are left unlabelled). Screenshots are in `data/`.

**Learning node.** Training is offline, the learned tree runs on the robot:

```bash
python3 -m venv .venv && .venv/bin/pip install numpy pillow scikit-learn matplotlib
.venv/bin/python train_table_classifier.py
```

This writes `../include/world_symbolic_perception/table_tree.hpp` (the tree as C++ `if`s), which
`ApproachColorBehaviour` calls on every camera image (port `use_learned_classifier`, default `true`;
`false` goes back to the hand-tuned range). Rebuild the package after retraining.

**Evaluation** (`results/`): the script tests by held-out *image* (train on `train.png` +
`book-shelf.png`, test on `train2.png` + `other-table.png`, and the reverse), because neighbouring
pixels are nearly identical and a random pixel split would leak the answer. It reports pixel-level
confusion matrices, accuracy / precision / recall / F1, an image-level "is the table seen?" check, and
compares against the old hand-tuned range.

- `results/metrics.md`: all numbers and the learned tree
- `results/confusion_matrices.png`, `results/tree.png`, `results/masks.png`

**Limits.** Four screenshots is little data. The tree it learns is just "hue > ~39 deg and
brightness > ~0.48": it has no upper hue limit because no training image has a bright, saturated blue or
green object. The held-out numbers are not better than the hand-tuned baseline (which was measured from
`train.png`, so it has seen part of the test data). More screenshots from other places in the world
(and anything new that is added to it) would make the evaluation more convincing: add them to `data/`
and `labels.py`, then rerun.

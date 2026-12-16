# Table learning node: online evaluation

Labelled frames: 15 (4 scored by a model that had not seen them). Model version 2, trained on 8574 table and 50000 other pixel samples.

Test-then-train (prequential): each labelled frame is classified by the current tree *before* it is added to the training data. Labels come from the depth image + Gazebo ground truth (see scripts/table_learning_node.py). Consecutive frames look alike, so these numbers are somewhat optimistic.

## Learned tree (frames it had not seen)

| | pred other | pred table |
|---|---:|---:|
| **true other** | 67047 | 30 |
| **true table** | 67 | 7179 |

accuracy 0.9987, precision 0.9958, recall 0.9908, F1 0.9933

## Hand-tuned HSV range (baseline), same frames

| | pred other | pred table |
|---|---:|---:|
| **true other** | 67072 | 5 |
| **true table** | 333 | 6913 |

accuracy 0.9955, precision 0.9993, recall 0.9540, F1 0.9761

## Hand-tuned HSV range, all labelled frames

| | pred other | pred table |
|---|---:|---:|
| **true other** | 275942 | 9 |
| **true table** | 369 | 8205 |

accuracy 0.9987, precision 0.9989, recall 0.9570, F1 0.9775

## Current tree

```
|--- val <= 0.48
|   |--- sat <= 0.00
|   |   |--- val <= 0.40
|   |   |   |--- val <= 0.03
|   |   |   |   |--- class: 0
|   |   |   |--- val >  0.03
|   |   |   |   |--- class: 0
|   |   |--- val >  0.40
|   |   |   |--- class: 1
|   |--- sat >  0.00
|   |   |--- sat <= 0.17
|   |   |   |--- hue <= 41.95
|   |   |   |   |--- class: 0
|   |   |   |--- hue >  41.95
|   |   |   |   |--- class: 0
|   |   |--- sat >  0.17
|   |   |   |--- hue <= 10.53
|   |   |   |   |--- class: 0
|   |   |   |--- hue >  10.53
|   |   |   |   |--- class: 0
|--- val >  0.48
|   |--- val <= 0.65
|   |   |--- hue <= 37.64
|   |   |   |--- sat <= 0.02
|   |   |   |   |--- class: 1
|   |   |   |--- sat >  0.02
|   |   |   |   |--- class: 0
|   |   |--- hue >  37.64
|   |   |   |--- hue <= 39.70
|   |   |   |   |--- class: 1
|   |   |   |--- hue >  39.70
|   |   |   |   |--- class: 1
|   |--- val >  0.65
|   |   |--- class: 0
```

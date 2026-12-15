# Table-top pixel classifier: evaluation
Decision tree on (hue, saturation, value), depth <= 4, min 200 samples per leaf. Positive = cafe table top, negative = everything else. Pixels near the table edge and the bowl are unlabelled and not counted.

## Fold A: train on train.png, book-shelf.png; test on train2.png, other-table.png

**learned tree** (610288 test pixels, 3144 table)

| | pred other | pred table |
|---|---:|---:|
| **true other** | 607076 | 68 |
| **true table** | 7 | 3137 |

accuracy 0.9999, precision 0.9788, recall 0.9978, F1 0.9882

**hand-tuned HSV range (baseline)** (610288 test pixels, 3144 table)

| | pred other | pred table |
|---|---:|---:|
| **true other** | 607144 | 0 |
| **true table** | 5 | 3139 |

accuracy 1.0000, precision 1.0000, recall 0.9984, F1 0.9992

Image level (is the table reported as visible, i.e. >= 0.5% matching pixels?):

| image | table really there | learned tree | baseline |
|---|---|---|---|
| train2.png | True | True (1.76%) | True (1.73%) |
| other-table.png | False | False (0.02%) | False (0.00%) |

## Fold B: train on train2.png, other-table.png; test on train.png, book-shelf.png

**learned tree** (604178 test pixels, 18484 table)

| | pred other | pred table |
|---|---:|---:|
| **true other** | 585165 | 529 |
| **true table** | 22 | 18462 |

accuracy 0.9991, precision 0.9721, recall 0.9988, F1 0.9853

**hand-tuned HSV range (baseline)** (604178 test pixels, 18484 table)

| | pred other | pred table |
|---|---:|---:|
| **true other** | 585633 | 61 |
| **true table** | 29 | 18455 |

accuracy 0.9999, precision 0.9967, recall 0.9984, F1 0.9976

Image level (is the table reported as visible, i.e. >= 0.5% matching pixels?):

| image | table really there | learned tree | baseline |
|---|---|---|---|
| train.png | True | True (8.38%) | True (8.02%) |
| book-shelf.png | False | False (0.00%) | False (0.00%) |

## Both folds pooled (every image is tested once, on a model that never saw it)

**learned tree**

| | pred other | pred table |
|---|---:|---:|
| **true other** | 1192241 | 597 |
| **true table** | 29 | 21599 |

accuracy 0.9995, precision 0.9731, recall 0.9987, F1 0.9857

**hand-tuned baseline**

| | pred other | pred table |
|---|---:|---:|
| **true other** | 1192777 | 61 |
| **true table** | 34 | 21594 |

accuracy 0.9999, precision 0.9972, recall 0.9984, F1 0.9978

## Final model (trained on all four images; training-set score, not a generalisation estimate)

| | pred other | pred table |
|---|---:|---:|
| **true other** | 1192719 | 119 |
| **true table** | 5 | 21623 |

accuracy 0.9999, precision 0.9945, recall 0.9998, F1 0.9971

```
|--- hue <= 39.17
|   |--- val <= 0.22
|   |   |--- val <= 0.21
|   |   |   |--- class: 0
|   |   |--- val >  0.21
|   |   |   |--- class: 0
|   |--- val >  0.22
|   |   |--- val <= 0.22
|   |   |   |--- class: 0
|   |   |--- val >  0.22
|   |   |   |--- class: 0
|--- hue >  39.17
|   |--- val <= 0.48
|   |   |--- val <= 0.26
|   |   |   |--- class: 0
|   |   |--- val >  0.26
|   |   |   |--- class: 0
|   |--- val >  0.48
|   |   |--- sat <= 0.42
|   |   |   |--- class: 1
|   |   |--- sat >  0.42
|   |   |   |--- val <= 0.56
|   |   |   |   |--- class: 1
|   |   |   |--- val >  0.56
|   |   |   |   |--- class: 1
```

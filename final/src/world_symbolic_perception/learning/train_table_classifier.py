#!/usr/bin/env python3
"""Learn a decision tree that tells table-top pixels from everything else, from pixel colour (HSV).

This replaces the hand-tuned HSV range in ApproachColorBehaviour. The tree is exported as plain C++
`if` statements (include/world_symbolic_perception/table_tree.hpp), so the robot needs no ML library.

    python3 train_table_classifier.py            # needs numpy, pillow, scikit-learn, matplotlib

Outputs (in learning/results/): confusion matrices, metrics.md, tree.txt, tree.png.
Evaluation is by held-out *image* (not random pixels), because neighbouring pixels are almost
identical and a random split would leak the answer.
"""
import colorsys
import json
import pathlib

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from sklearn.metrics import confusion_matrix
from sklearn.tree import DecisionTreeClassifier, export_text, plot_tree

import labels

HERE = pathlib.Path(__file__).resolve().parent
DATA = HERE / "data"
OUT = HERE / "results"
HEADER = HERE.parent / "include" / "world_symbolic_perception" / "table_tree.hpp"
SEED = 0
MAX_DEPTH = 4
MIN_LEAF = 200
FEATURES = ["hue", "sat", "val"]
# The hand-tuned range the learned tree replaces (ApproachColorBehaviour defaults), for comparison
BASELINE = dict(hue=(35.0, 48.0), sat=(0.40, 0.68), val=(0.45, 0.72))
MIN_AREA = 0.005  # image-level "table seen" threshold, same as ApproachColorBehaviour's min_area


def rgb_to_hsv_array(rgb):
    """rgb: (N,3) uint8 -> (N,3) float [hue deg, sat 0-1, val 0-1], same convention as color_detector.hpp."""
    c = rgb.astype(np.float64) / 255.0
    r, g, b = c[:, 0], c[:, 1], c[:, 2]
    mx, mn = c.max(1), c.min(1)
    d = mx - mn
    h = np.zeros_like(mx)
    nz = d > 0
    with np.errstate(divide="ignore", invalid="ignore"):
        hr = 60.0 * ((g - b) / d)
        hg = 60.0 * ((b - r) / d + 2.0)
        hb = 60.0 * ((r - g) / d + 4.0)
    h = np.where(nz & (mx == r), hr, h)
    h = np.where(nz & (mx == g) & (mx != r), hg, h)
    h = np.where(nz & (mx == b) & (mx != r) & (mx != g), hb, h)
    h = np.where(h < 0, h + 360.0, h)
    s = np.where(mx > 0, d / np.where(mx > 0, mx, 1), 0.0)
    return np.stack([h, s, mx], axis=1)


def load_image(name):
    """Returns (hsv features (H*W,3), labels (H*W,) with 1 table / 0 other / -1 ignore)."""
    im = Image.open(DATA / name).convert("RGB")
    w, h = im.size
    spec = labels.IMAGES[name]
    pos = Image.new("L", (w, h), 0)
    ign = Image.new("L", (w, h), 0)
    for poly in spec["positive"]:
        ImageDraw.Draw(pos).polygon(poly, fill=255)
    # ignore band around the positive area, so blurry edge pixels are not labelled either way
    if spec["positive"]:
        grown = pos.filter(ImageFilter.MaxFilter(2 * labels.IGNORE_BORDER_PX + 1))
        eroded = pos.filter(ImageFilter.MinFilter(2 * labels.IGNORE_BORDER_PX + 1))
        ign = Image.fromarray(np.maximum(np.array(grown) - np.array(eroded), 0).astype(np.uint8))
        pos = eroded
    for cx, cy, rx, ry in spec["ignore_ellipses"]:
        ImageDraw.Draw(ign).ellipse((cx - rx, cy - ry, cx + rx, cy + ry), fill=255)
    y = np.where(np.array(ign).ravel() > 0, -1, np.where(np.array(pos).ravel() > 0, 1, 0))
    return rgb_to_hsv_array(np.array(im).reshape(-1, 3)), y


def stack(names, cache):
    X = np.concatenate([cache[n][0] for n in names])
    y = np.concatenate([cache[n][1] for n in names])
    keep = y >= 0
    return X[keep], y[keep]


def baseline_predict(X):
    ok = np.ones(len(X), bool)
    for i, f in enumerate(FEATURES):
        lo, hi = BASELINE[f]
        ok &= (X[:, i] >= lo) & (X[:, i] <= hi)
    return ok.astype(int)


def fit(X, y):
    # class_weight: the table covers a few percent of the pixels, do not let "other" dominate
    return DecisionTreeClassifier(max_depth=MAX_DEPTH, min_samples_leaf=MIN_LEAF,
                                  class_weight="balanced", random_state=SEED).fit(X, y)


def scores(y, p):
    cm = confusion_matrix(y, p, labels=[0, 1])
    tn, fp, fn, tp = cm.ravel()
    prec = tp / (tp + fp) if tp + fp else float("nan")
    rec = tp / (tp + fn) if tp + fn else float("nan")
    f1 = 2 * prec * rec / (prec + rec) if prec + rec else float("nan")
    return cm, dict(accuracy=(tp + tn) / cm.sum(), precision=prec, recall=rec, f1=f1)


def cm_md(cm):
    return ("| | pred other | pred table |\n|---|---:|---:|\n"
            f"| **true other** | {cm[0,0]} | {cm[0,1]} |\n| **true table** | {cm[1,0]} | {cm[1,1]} |\n")


def plot_cm(ax, cm, title):
    ax.imshow(cm, cmap="Blues")
    for i in range(2):
        for j in range(2):
            ax.text(j, i, f"{cm[i, j]}", ha="center", va="center",
                    color="white" if cm[i, j] > cm.max() / 2 else "black")
    ax.set_xticks([0, 1], ["other", "table"]); ax.set_yticks([0, 1], ["other", "table"])
    ax.set_xlabel("predicted"); ax.set_ylabel("true"); ax.set_title(title, fontsize=9)


def image_level(model, name, cache):
    """Does the detector say 'table visible' for the whole image (matching fraction >= MIN_AREA)?"""
    X = cache[name][0]
    frac = (model(X) == 1).mean()
    return frac >= MIN_AREA, frac


def tree_to_cpp(tree):
    t = tree.tree_

    def leaf_class(node):
        v = t.value[node][0]
        return bool(v[1] > v[0])

    def uniform(node):
        """Class of the subtree if every leaf below agrees (the split is then redundant), else None."""
        if t.children_left[node] == -1:
            return leaf_class(node)
        a, b = uniform(t.children_left[node]), uniform(t.children_right[node])
        return a if a is not None and a == b else None

    lines = []

    def rec(node, indent):
        pad = "    " * indent
        u = uniform(node)
        if u is not None:
            lines.append(f"{pad}return {'true' if u else 'false'};")
            return
        f = FEATURES[t.feature[node]]
        lines.append(f"{pad}if ({f} <= {t.threshold[node]:.6f}) {{")
        rec(t.children_left[node], indent + 1)
        lines.append(f"{pad}}} else {{")
        rec(t.children_right[node], indent + 1)
        lines.append(f"{pad}}}")

    rec(0, 1)
    return "\n".join(lines)


def write_header(tree, meta):
    HEADER.write_text(f"""// GENERATED by learning/train_table_classifier.py -- do not edit by hand.
// Decision tree (depth {meta['depth']}, {meta['leaves']} leaves) learned from labelled pixels of the
// screenshots in learning/data; see learning/results/metrics.md for how well it does.
#ifndef TABLE_TREE_HPP
#define TABLE_TREE_HPP

namespace table_tree
{{

/** hue in degrees [0, 360), sat and val in [0, 1]. True if the pixel looks like the cafe table top. */
inline bool is_table([[maybe_unused]] double hue, [[maybe_unused]] double sat, [[maybe_unused]] double val)
{{
{tree_to_cpp(tree)}
}}

}}  // namespace table_tree

#endif
""")


def main():
    OUT.mkdir(exist_ok=True)
    names = list(labels.IMAGES)
    cache = {n: load_image(n) for n in names}

    # Held-out-image evaluation: train on one table image + one negative image, test on the other two.
    folds = [
        ("A", ["train.png", "book-shelf.png"], ["train2.png", "other-table.png"]),
        ("B", ["train2.png", "other-table.png"], ["train.png", "book-shelf.png"]),
    ]
    md = ["# Table-top pixel classifier: evaluation\n",
          "Decision tree on (hue, saturation, value), depth <= %d, min %d samples per leaf. "
          "Positive = cafe table top, negative = everything else. Pixels near the table edge and the "
          "bowl are unlabelled and not counted.\n" % (MAX_DEPTH, MIN_LEAF)]
    fig, axes = plt.subplots(len(folds), 2, figsize=(7, 3.2 * len(folds)))
    pooled = {"tree": [[], []], "baseline": [[], []]}
    for k, (tag, tr, te) in enumerate(folds):
        Xtr, ytr = stack(tr, cache)
        Xte, yte = stack(te, cache)
        model = fit(Xtr, ytr)
        md.append(f"\n## Fold {tag}: train on {', '.join(tr)}; test on {', '.join(te)}\n")
        for j, (label, pred) in enumerate([("learned tree", model.predict(Xte)),
                                           ("hand-tuned HSV range (baseline)", baseline_predict(Xte))]):
            cm, s = scores(yte, pred)
            md.append(f"\n**{label}** ({len(yte)} test pixels, {int(yte.sum())} table)\n\n{cm_md(cm)}\n"
                      f"accuracy {s['accuracy']:.4f}, precision {s['precision']:.4f}, "
                      f"recall {s['recall']:.4f}, F1 {s['f1']:.4f}\n")
            plot_cm(axes[k, j], cm, f"fold {tag}: {label.split(' (')[0]}")
            key = "tree" if j == 0 else "baseline"
            pooled[key][0].append(yte); pooled[key][1].append(pred)
        md.append("\nImage level (is the table reported as visible, i.e. >= %.1f%% matching pixels?):\n\n"
                  "| image | table really there | learned tree | baseline |\n|---|---|---|---|\n" % (MIN_AREA * 100))
        for n in te:
            truth = bool(labels.IMAGES[n]["positive"])
            a, fa = image_level(lambda X: model.predict(X), n, cache)
            b, fb = image_level(baseline_predict, n, cache)
            md.append(f"| {n} | {truth} | {a} ({fa*100:.2f}%) | {b} ({fb*100:.2f}%) |\n")
    fig.tight_layout(); fig.savefig(OUT / "confusion_matrices.png", dpi=140); plt.close(fig)

    md.append("\n## Both folds pooled (every image is tested once, on a model that never saw it)\n")
    for key, label in [("tree", "learned tree"), ("baseline", "hand-tuned baseline")]:
        cm, s = scores(np.concatenate(pooled[key][0]), np.concatenate(pooled[key][1]))
        md.append(f"\n**{label}**\n\n{cm_md(cm)}\naccuracy {s['accuracy']:.4f}, precision {s['precision']:.4f}, "
                  f"recall {s['recall']:.4f}, F1 {s['f1']:.4f}\n")

    # Final model: all four images
    X, y = stack(names, cache)
    final = fit(X, y)
    cm, s = scores(y, final.predict(X))
    md.append("\n## Final model (trained on all four images; training-set score, not a generalisation estimate)\n"
              f"\n{cm_md(cm)}\naccuracy {s['accuracy']:.4f}, precision {s['precision']:.4f}, "
              f"recall {s['recall']:.4f}, F1 {s['f1']:.4f}\n")
    md.append("\n```\n" + export_text(final, feature_names=FEATURES) + "```\n")
    (OUT / "metrics.md").write_text("".join(md))
    (OUT / "tree.txt").write_text(export_text(final, feature_names=FEATURES))
    fig = plt.figure(figsize=(14, 6))
    plot_tree(final, feature_names=FEATURES, class_names=["other", "table"], filled=True, impurity=False, fontsize=8)
    fig.savefig(OUT / "tree.png", dpi=120); plt.close(fig)

    # Per-image masks for eyeballing
    fig, axes = plt.subplots(2, len(names), figsize=(3.2 * len(names), 5))
    for i, n in enumerate(names):
        rgb = np.array(Image.open(DATA / n).convert("RGB"))
        mask = final.predict(cache[n][0]).reshape(rgb.shape[:2])
        axes[0, i].imshow(rgb); axes[0, i].set_title(n, fontsize=8)
        axes[1, i].imshow(mask, cmap="gray"); axes[1, i].set_title("predicted table", fontsize=8)
        for a in axes[:, i]: a.axis("off")
    fig.tight_layout(); fig.savefig(OUT / "masks.png", dpi=110); plt.close(fig)

    write_header(final, dict(depth=final.get_depth(), leaves=final.get_n_leaves()))
    print((OUT / "metrics.md").read_text())


if __name__ == "__main__":
    main()

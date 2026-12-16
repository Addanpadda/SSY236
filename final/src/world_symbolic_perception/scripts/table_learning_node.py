#!/usr/bin/env python3
"""
T02 learning node: learns, while the robot runs, to recognise the cafe table top in the head camera image,
and tells the behaviour tree where the table is.

Observations (inputs)
  - RGB + depth image of the head camera (/head_front_camera/rgb/image_raw, .../depth/image_raw, camera_info)
  - the robot's pose and the table's 3D bounding box from Gazebo (/gazebo/model_states, /gazebo/bounding_boxes)
  - TF from the robot base to the camera (the head can move)

Self-supervised labels
  Every `label_period_s` the node takes the current image and back-projects each sampled pixel into the
  world using its depth. A pixel whose 3D point lies on the table-top surface (inside the table's box
  in x/y, within `surface_tol_m` of its top height) is "table" (1). Points near the table's edge or just
  above / below the surface are left unlabelled, and everything else (floor, walls, the other table, the
  bowl, ...) is "other" (0). Gazebo's ground truth is the teacher, so nobody has to draw labels by hand.

Learning
  The labelled pixels' colours (hue, saturation, value) go into a sample store (one reservoir per class,
  so old and new views are both kept). Every `retrain_every` labelled frames the node refits a decision
  decision tree on (hue, saturation, value).

Decision (output)
  For every camera image the current tree classifies the pixels. It publishes on /table_learning/detection
  (TableDetection) whether the table is visible and where it is (horizontal offset). ApproachColorBehaviour
  steers with it. /table_learning/image shows the prediction (magenta) and the labels (green: table,
  yellow: not labelled).

Evaluation
  Test-then-train (prequential): every labelled frame is first classified by the current model, which has
  never seen that frame, and only then added to the training data. The node keeps a running confusion
  matrix for the learned tree and for the old hand-tuned HSV range, publishes it as JSON on
  /table_learning/metrics and writes online_metrics.md, confusion_matrices.png, learning_curve.png,
  tree.txt and dataset.npz to `output_dir`.
"""

import json
import math
import pathlib
import threading
from collections import deque
from types import SimpleNamespace

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from gazebo_msgs.msg import ModelStates
from vision_msgs.msg import Detection3DArray
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from sklearn.tree import DecisionTreeClassifier, export_text

from world_symbolic_perception.msg import TableDetection

FEATURES = ['hue', 'sat', 'val']
# The hand-tuned range ApproachColorBehaviour used before (its default ports), kept as a baseline
BASELINE = dict(hue=(35.0, 48.0), sat=(0.40, 0.68), val=(0.45, 0.72))
IGNORE = -1


# ----------------------------------------------------------------------------------------------
# Small helpers (no ROS)
# ----------------------------------------------------------------------------------------------
def rgb_to_hsv(rgb):
    """rgb: (N,3) uint8 -> (N,3) float [hue deg, sat 0-1, val 0-1], same convention as color_detector.hpp."""
    c = rgb.astype(np.float64) / 255.0
    r, g, b = c[:, 0], c[:, 1], c[:, 2]
    mx, mn = c.max(1), c.min(1)
    d = mx - mn
    nz = d > 0
    safe_d = np.where(nz, d, 1.0)
    hr = 60.0 * ((g - b) / safe_d)
    hg = 60.0 * ((b - r) / safe_d + 2.0)
    hb = 60.0 * ((r - g) / safe_d + 4.0)
    h = np.where(mx == r, hr, np.where(mx == g, hg, hb))
    h = np.where(nz, h, 0.0)
    h = np.where(h < 0, h + 360.0, h)
    s = np.where(mx > 0, d / np.where(mx > 0, mx, 1.0), 0.0)
    return np.stack([h, s, mx], axis=1)


def baseline_predict(hsv):
    ok = np.ones(len(hsv), bool)
    for i, f in enumerate(FEATURES):
        lo, hi = BASELINE[f]
        ok &= (hsv[:, i] >= lo) & (hsv[:, i] <= hi)
    return ok.astype(int)


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def image_to_rgb(msg):
    """sensor_msgs/Image (rgb8, bgr8, rgba8, bgra8) -> (H, W, 3) uint8 RGB, or None."""
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(msg.encoding)
    if channels is None:
        return None
    buf = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    img = buf[:, :msg.width * channels].reshape(msg.height, msg.width, channels)[:, :, :3]
    return img[:, :, ::-1] if msg.encoding.startswith('bgr') else img


def depth_to_metres(msg):
    """sensor_msgs/Image (32FC1 in m or 16UC1 in mm) -> (H, W) float32 metres, or None."""
    if msg.encoding == '32FC1':
        buf = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)
        return buf[:, :msg.width]
    if msg.encoding == '16UC1':
        buf = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)
        d = buf[:, :msg.width].astype(np.float32) / 1000.0
        d[d == 0] = np.nan
        return d
    return None


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def scores(cm):
    tn, fp, fn, tp = (int(v) for v in cm.ravel())
    prec = tp / (tp + fp) if tp + fp else float('nan')
    rec = tp / (tp + fn) if tp + fn else float('nan')
    f1 = 2 * tp / (2 * tp + fp + fn) if 2 * tp + fp + fn else float('nan')
    total = tn + fp + fn + tp
    return dict(accuracy=(tp + tn) / total if total else float('nan'), precision=prec, recall=rec, f1=f1)


def confusion(y, p):
    cm = np.zeros((2, 2), np.int64)
    np.add.at(cm, (y.astype(int), p.astype(int)), 1)
    return cm


class Reservoir:
    """Keeps a uniform random sample of at most `capacity` rows of everything that was added."""

    def __init__(self, capacity, rng):
        self.capacity, self.rng = capacity, rng
        self.data = np.empty((0, 3))
        self.seen = 0

    def add(self, rows):
        if len(rows) == 0:
            return
        free = self.capacity - len(self.data)
        if free > 0:
            self.data = np.concatenate([self.data, rows[:free]])
            self.seen += min(free, len(rows))
            rows = rows[free:]
        if len(rows):
            # Row number seen+i replaces a random slot with probability capacity / (seen+i+1)
            j = self.rng.integers(0, self.seen + np.arange(len(rows)) + 1)
            keep = j < self.capacity
            self.data[j[keep]] = rows[keep]
            self.seen += len(rows)


# ----------------------------------------------------------------------------------------------
# The node
# ----------------------------------------------------------------------------------------------
class TableLearningNode(Node):
    def __init__(self):
        super().__init__('table_learning_node')
        p = self.declare_parameter
        p('image_topic', '/head_front_camera/rgb/image_raw')
        p('depth_topic', '/head_front_camera/depth/image_raw')
        p('camera_info_topic', '/head_front_camera/rgb/camera_info')
        p('model_states_topic', '/gazebo/model_states')
        p('bbox_topic', '/gazebo/bounding_boxes')
        p('table_model', 'cafe_table')
        p('robot_model', 'tiago')
        p('robot_base_frame', 'base_footprint')   # frame of the robot's Gazebo model pose
        p('label_period_s', 1.0)       # take a labelled frame at most this often (sim time)
        p('sample_stride', 4)          # use every n-th pixel in x and y
        p('surface_tol_m', 0.02)       # |z - table top| below this (and inside the top) = table
        p('edge_margin_m', 0.05)       # unlabelled band around the table top's outline
        p('near_surface_m', 0.06)      # points this close above/below the top near the table: unlabelled
        p('max_pose_age_s', 0.1)       # skip labelling when the robot pose is older than this (vs. image)
        p('retrain_every', 3)          # labelled frames between retrainings
        p('min_positive_samples', 300)  # table pixels needed before the first model is trained
        p('max_samples_per_class', 50000)
        p('max_depth', 4)
        p('min_samples_leaf', 50)
        p('min_area', 0.005)           # same "table seen" threshold as ApproachColorBehaviour
        p('output_dir', str(pathlib.Path.home() / '.ros' / 'table_learning'))
        p('load_dataset', False)       # start from the samples a previous run saved in output_dir
        p('seed', 0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = {n: g(n) for n in [
            'table_model', 'robot_model', 'robot_base_frame', 'label_period_s', 'sample_stride',
            'surface_tol_m', 'edge_margin_m', 'near_surface_m', 'max_pose_age_s', 'retrain_every',
            'min_positive_samples', 'max_samples_per_class', 'max_depth', 'min_samples_leaf', 'min_area', 'seed']}
        self.out = pathlib.Path(g('output_dir')).expanduser()
        self.out.mkdir(parents=True, exist_ok=True)

        rng = np.random.default_rng(self.cfg['seed'])
        self.store = {0: Reservoir(self.cfg['max_samples_per_class'], rng),
                      1: Reservoir(self.cfg['max_samples_per_class'], rng)}
        self.model = None
        self.model_version = 0
        self.labelled_frames = 0
        self.frames_since_train = 0
        self.last_label_time = -math.inf
        self.history = []            # per labelled frame: dict with confusion counts (prequential)
        self.cm_tree = np.zeros((2, 2), np.int64)
        self.cm_base = np.zeros((2, 2), np.int64)
        self.lock = threading.Lock()  # guards the model, the sample store and the evaluation counts
        self.saver = None             # thread writing the outputs

        self.camera_info = None
        self.table_box = None        # (xmin, xmax, ymin, ymax, ztop) in the Gazebo world frame
        self.poses = deque(maxlen=200)  # (sim time s, R_world_base, t_world_base)
        self.depths = deque(maxlen=10)

        if g('load_dataset'):
            self.load_dataset()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_camera_info, 1)
        self.create_subscription(ModelStates, g('model_states_topic'), self.on_model_states, 10)
        self.create_subscription(Detection3DArray, g('bbox_topic'), self.on_bboxes, 1)
        self.create_subscription(Image, g('depth_topic'), self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, g('image_topic'), self.on_image, qos_profile_sensor_data)
        self.detection_pub = self.create_publisher(TableDetection, '/table_learning/detection', 10)
        self.image_pub = self.create_publisher(Image, '/table_learning/image', 1)
        self.metrics_pub = self.create_publisher(String, '/table_learning/metrics', 10)

        self.get_logger().info(
            f"Learning to recognise '{self.cfg['table_model']}' from the camera; results go to {self.out}")

    # --- Observations ------------------------------------------------------------------------
    def on_camera_info(self, msg):
        self.camera_info = (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.header.frame_id)

    def on_model_states(self, msg):
        try:
            i = msg.name.index(self.cfg['robot_model'])
        except ValueError:
            return
        q, t = msg.pose[i].orientation, msg.pose[i].position
        now = self.get_clock().now().nanoseconds * 1e-9
        self.poses.append((now, quat_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])))

    def on_bboxes(self, msg):
        for det in msg.detections:
            if det.id == self.cfg['table_model']:
                c, s = det.bbox.center.position, det.bbox.size
                self.table_box = (c.x - s.x / 2, c.x + s.x / 2, c.y - s.y / 2, c.y + s.y / 2, c.z + s.z / 2)
                return

    def on_depth(self, msg):
        self.depths.append(msg)

    def on_image(self, msg):
        rgb = image_to_rgb(msg)
        if rgb is None:
            self.get_logger().warn(f'Unsupported image encoding {msg.encoding}', throttle_duration_sec=5.0)
            return
        h, w, _ = rgb.shape
        s = int(self.cfg['sample_stride'])
        grid_rgb = rgb[::s, ::s]
        hsv = rgb_to_hsv(grid_rgb.reshape(-1, 3))

        t_img = stamp_to_sec(msg.header.stamp)
        if t_img - self.last_label_time >= self.cfg['label_period_s']:
            if self.learn_from(msg, rgb, hsv, t_img):
                self.last_label_time = t_img

        self.decide(msg, hsv, grid_rgb.shape[:2], w)

    # --- Labelling -----------------------------------------------------------------------------
    def labels_for(self, msg, t_img):
        """Labels (1 table / 0 other / -1 ignore) for the sampled pixels, or None if this frame cannot be labelled."""
        if self.camera_info is None or self.table_box is None or not self.poses:
            return None
        depth_msg = min(self.depths, key=lambda d: abs(stamp_to_sec(d.header.stamp) - t_img), default=None)
        if depth_msg is None or abs(stamp_to_sec(depth_msg.header.stamp) - t_img) > 0.02:
            return None
        depth = depth_to_metres(depth_msg)
        if depth is None or depth.shape != (msg.height, msg.width):
            return None

        # Robot pose (Gazebo ground truth) closest in time to the image
        t_pose, R_wb, t_wb = min(self.poses, key=lambda p: abs(p[0] - t_img))
        if abs(t_pose - t_img) > self.cfg['max_pose_age_s']:
            self.get_logger().warn('Robot pose and camera image are out of sync (is use_sim_time set?)',
                                   throttle_duration_sec=10.0)
            return None
        # Camera pose on the robot (TF; the head can move)
        cam_frame = msg.header.frame_id or self.camera_info[4]
        try:
            tf = self.tf_buffer.lookup_transform(self.cfg['robot_base_frame'], cam_frame, Time.from_msg(msg.header.stamp))
        except Exception:  # noqa: BLE001 -- fall back to the latest transform (the head rarely moves)
            try:
                tf = self.tf_buffer.lookup_transform(self.cfg['robot_base_frame'], cam_frame, Time())
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'No transform {self.cfg["robot_base_frame"]} -> {cam_frame}: {e}',
                                       throttle_duration_sec=10.0)
                return None
        q, tr = tf.transform.rotation, tf.transform.translation
        R_bc, t_bc = quat_to_matrix(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])
        R_wc, t_wc = R_wb @ R_bc, R_wb @ t_bc + t_wb

        # Back-project the sampled pixels with their depth and move them into the world frame
        fx, fy, cx, cy, _ = self.camera_info
        s = int(self.cfg['sample_stride'])
        v, u = np.mgrid[0:msg.height:s, 0:msg.width:s]
        z = depth[::s, ::s].astype(np.float64)
        pts_c = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=-1).reshape(-1, 3)
        with np.errstate(invalid='ignore'):
            pts_w = pts_c @ R_wc.T + t_wc

        xmin, xmax, ymin, ymax, ztop = self.table_box
        m, tol, near = self.cfg['edge_margin_m'], self.cfg['surface_tol_m'], self.cfg['near_surface_m']
        x, y, dz = pts_w[:, 0], pts_w[:, 1], pts_w[:, 2] - ztop
        with np.errstate(invalid='ignore'):
            inside = (x > xmin + m) & (x < xmax - m) & (y > ymin + m) & (y < ymax - m)
            around = (x > xmin - m) & (x < xmax + m) & (y > ymin - m) & (y < ymax + m)
            table = inside & (np.abs(dz) < tol)
            unsure = around & (dz > -near) & (dz < near) & ~table
        labels = np.where(table, 1, np.where(unsure, IGNORE, 0))
        zf = z.ravel()
        labels[np.isnan(zf) | (zf <= 0)] = IGNORE   # no depth: unknown (+inf, i.e. far away, stays "other")
        return labels

    def learn_from(self, msg, rgb, hsv, t_img):
        labels = self.labels_for(msg, t_img)
        if labels is None:
            return False
        keep = labels != IGNORE
        X, y = hsv[keep], labels[keep]

        with self.lock:
            # Test, then train: score the frame with the model that has not seen it yet
            record = dict(frame=self.labelled_frames, time=round(t_img, 2), model_version=self.model_version,
                          table_pixels=int(y.sum()), pixels=int(len(y)))
            base_cm = confusion(y, baseline_predict(X))
            self.cm_base += base_cm
            record['baseline_cm'] = base_cm.tolist()
            if self.model is not None:
                tree_cm = confusion(y, self.model.predict(X))
                self.cm_tree += tree_cm
                record['tree_cm'] = tree_cm.tolist()
            self.history.append(record)

            self.store[1].add(X[y == 1])
            self.store[0].add(X[y == 0])
            self.labelled_frames += 1
            self.frames_since_train += 1
            n_pos, n_neg = len(self.store[1].data), len(self.store[0].data)
            if (self.frames_since_train >= self.cfg['retrain_every'] or self.model is None) \
                    and n_pos >= self.cfg['min_positive_samples'] and n_neg >= self.cfg['min_positive_samples']:
                self.retrain()
            metrics = self.metrics_dict(self.snapshot())

        self.metrics_pub.publish(String(data=json.dumps(metrics)))
        self.get_logger().info(
            f"Labelled frame {self.labelled_frames}: {int(y.sum())} table / {int((y == 0).sum())} other pixels; "
            f"store {n_pos} table / {n_neg} other; model v{self.model_version}"
            + (f"; prequential F1 tree {metrics['tree']['f1']:.3f} vs hand-tuned {metrics['baseline']['f1']:.3f}"
               if self.model is not None and 'tree' in metrics else ''),
            throttle_duration_sec=2.0)
        self.publish_debug(msg, rgb, labels)
        return True

    def retrain(self):
        X = np.concatenate([self.store[0].data, self.store[1].data])
        y = np.concatenate([np.zeros(len(self.store[0].data), int), np.ones(len(self.store[1].data), int)])
        # class_weight: the table covers a few percent of the pixels, do not let "other" dominate
        self.model = DecisionTreeClassifier(
            max_depth=self.cfg['max_depth'], min_samples_leaf=self.cfg['min_samples_leaf'],
            class_weight='balanced', random_state=self.cfg['seed']).fit(X, y)
        self.model_version += 1
        self.frames_since_train = 0
        self.get_logger().info(f'Retrained: model v{self.model_version} from {len(y)} samples ({int(y.sum())} table)')
        if self.model_version == 1:
            self.get_logger().info('First model ready: /table_learning/detection now reports the table')
        self.save_in_background()

    # --- Decision ----------------------------------------------------------------------------
    def decide(self, msg, hsv, grid_shape, width):
        out = TableDetection()
        out.header = msg.header
        with self.lock:
            model = self.model
            out.model_version = self.model_version
            out.labelled_frames = self.labelled_frames
        out.model_ready = model is not None
        if model is not None:
            pred = model.predict(hsv).reshape(grid_shape)
            area = float(pred.mean())
            out.area_fraction = area
            if pred.any() and area >= self.cfg['min_area']:
                xs = np.nonzero(pred)[1] * int(self.cfg['sample_stride'])
                out.table_visible = True
                out.center_x = float(xs.mean() / (width / 2.0) - 1.0)
        self.detection_pub.publish(out)

    def publish_debug(self, msg, rgb, labels):
        if self.image_pub.get_subscription_count() == 0:
            return
        img = rgb.copy()
        if self.model is not None:
            h, w, _ = img.shape
            pred = self.model.predict(rgb_to_hsv(img.reshape(-1, 3))).reshape(h, w).astype(bool)
            img[pred] = (img[pred] * 0.4 + np.array([153, 0, 153])).astype(np.uint8)
        s = int(self.cfg['sample_stride'])
        lab = labels.reshape(img[::s, ::s].shape[:2])
        grid = img[::s, ::s]  # a view: writing to it marks the sampled pixels
        grid[lab == 1] = (0, 255, 0)
        grid[lab == IGNORE] = (255, 255, 0)
        out = Image(header=msg.header, height=img.shape[0], width=img.shape[1], encoding='rgb8',
                    is_bigendian=0, step=img.shape[1] * 3, data=img.tobytes())
        self.image_pub.publish(out)

    # --- Evaluation output -------------------------------------------------------------------
    def snapshot(self, with_data=False):
        """Copies what the evaluation output needs, so it can be written without holding the lock.
        Call with self.lock held."""
        snap = SimpleNamespace(
            labelled_frames=self.labelled_frames, model_version=self.model_version, model=self.model,
            n_table=len(self.store[1].data), n_other=len(self.store[0].data),
            cm_tree=self.cm_tree.copy(), cm_base=self.cm_base.copy(), history=list(self.history))
        if with_data:
            snap.table, snap.other = self.store[1].data.copy(), self.store[0].data.copy()
            snap.seen_table, snap.seen_other = self.store[1].seen, self.store[0].seen
        return snap

    @staticmethod
    def metrics_dict(snap):
        d = dict(labelled_frames=snap.labelled_frames, model_version=snap.model_version,
                 samples={'table': snap.n_table, 'other': snap.n_other},
                 baseline=dict(confusion=snap.cm_base.tolist(), **scores(snap.cm_base)))
        if snap.cm_tree.sum():
            d['tree'] = dict(confusion=snap.cm_tree.tolist(), **scores(snap.cm_tree))
        return d

    def save_in_background(self):
        """Writes the outputs from a thread, so deciding never waits for disk or plotting. Call with self.lock held."""
        if self.saver is not None and self.saver.is_alive():
            return  # still writing the previous version; the next retraining (or shutdown) saves again
        self.saver = threading.Thread(target=self.write_outputs, args=(self.snapshot(with_data=True),), daemon=True)
        self.saver.start()

    def write_outputs(self, snap):
        """Writes the dataset, the tree and the evaluation to output_dir."""
        try:
            np.savez_compressed(self.out / 'dataset.npz', other=snap.other, table=snap.table,
                                seen_other=snap.seen_other, seen_table=snap.seen_table)
            if snap.model is not None:
                (self.out / 'tree.txt').write_text(export_text(snap.model, feature_names=FEATURES))
            (self.out / 'online_metrics.json').write_text(json.dumps(
                dict(metrics=self.metrics_dict(snap), frames=snap.history), indent=1))
            (self.out / 'online_metrics.md').write_text(self.metrics_markdown(snap))
            self.save_plots(snap)
        except Exception as e:  # noqa: BLE001 -- never let a full disk etc. take the node down
            self.get_logger().error(f'Could not write the results to {self.out}: {e}')

    def metrics_markdown(self, snap):
        def cm_md(cm):
            return ('| | pred other | pred table |\n|---|---:|---:|\n'
                    f'| **true other** | {cm[0, 0]} | {cm[0, 1]} |\n| **true table** | {cm[1, 0]} | {cm[1, 1]} |\n')

        def line(cm):
            s = scores(cm)
            return (f"accuracy {s['accuracy']:.4f}, precision {s['precision']:.4f}, "
                    f"recall {s['recall']:.4f}, F1 {s['f1']:.4f}\n")

        tested = [r for r in snap.history if 'tree_cm' in r]
        base_on_tested = sum((np.array(r['baseline_cm']) for r in tested), np.zeros((2, 2), np.int64))
        md = ['# Table learning node: online evaluation\n\n',
              f'Labelled frames: {snap.labelled_frames} ({len(tested)} scored by a model that had not seen them). '
              f'Model version {snap.model_version}, trained on {snap.n_table} table and '
              f'{snap.n_other} other pixel samples.\n\n',
              'Test-then-train (prequential): each labelled frame is classified by the current tree *before* '
              'it is added to the training data. Labels come from the depth image + Gazebo ground truth '
              '(see scripts/table_learning_node.py). Consecutive frames look alike, so these numbers are '
              'somewhat optimistic.\n\n']
        if tested:
            md += ['## Learned tree (frames it had not seen)\n\n', cm_md(snap.cm_tree), '\n', line(snap.cm_tree),
                   '\n## Hand-tuned HSV range (baseline), same frames\n\n', cm_md(base_on_tested), '\n',
                   line(base_on_tested)]
        md += ['\n## Hand-tuned HSV range, all labelled frames\n\n', cm_md(snap.cm_base), '\n', line(snap.cm_base)]
        if snap.model is not None:
            md += ['\n## Current tree\n\n```\n', export_text(snap.model, feature_names=FEATURES), '```\n']
        return ''.join(md)

    def save_plots(self, snap):
        tested = [r for r in snap.history if 'tree_cm' in r]
        base_on_tested = sum((np.array(r['baseline_cm']) for r in tested), np.zeros((2, 2), np.int64))
        fig, axes = plt.subplots(1, 2, figsize=(7, 3.4))
        for ax, cm, title in [(axes[0], snap.cm_tree, 'learned tree (online)'),
                              (axes[1], base_on_tested, 'hand-tuned HSV range')]:
            rates = cm / np.maximum(cm.sum(axis=1, keepdims=True), 1)  # colour = share of the true class
            ax.imshow(rates, cmap='Blues', vmin=0, vmax=1)
            for i in range(2):
                for j in range(2):
                    ax.text(j, i, f'{cm[i, j]}\n({rates[i, j] * 100:.1f}%)', ha='center', va='center',
                            color='white' if rates[i, j] > 0.5 else 'black', fontsize=8)
            ax.set_xticks([0, 1])
            ax.set_xticklabels(['other', 'table'])
            ax.set_yticks([0, 1])
            ax.set_yticklabels(['other', 'table'])
            ax.set_xlabel('predicted')
            ax.set_ylabel('true')
            ax.set_title(title, fontsize=9)
        fig.suptitle(f'{len(tested)} frames, each scored before it was learned from', fontsize=9)
        fig.tight_layout()
        fig.savefig(self.out / 'confusion_matrices.png', dpi=140)
        plt.close(fig)

        if len(tested) >= 2:
            def rolling_f1(key, window=5):
                vals = []
                for k in range(len(tested)):
                    cm = sum(np.array(r[key]) for r in tested[max(0, k - window + 1):k + 1])
                    vals.append(scores(cm)['f1'])
                return vals
            frames = [r['frame'] for r in tested]
            fig, ax = plt.subplots(figsize=(6, 3.2))
            ax.plot(frames, rolling_f1('tree_cm'), label='learned tree', color='#1f5fa8')
            ax.plot(frames, rolling_f1('baseline_cm'), label='hand-tuned range', color='#999999', linestyle='--')
            ax.set_xlabel('labelled frame')
            ax.set_ylabel('F1 (last 5 frames)')
            ax.set_ylim(0, 1.02)
            ax.legend(frameon=False, fontsize=8)
            ax.set_title('Online learning curve (each frame scored before it is learned from)', fontsize=9)
            fig.tight_layout()
            fig.savefig(self.out / 'learning_curve.png', dpi=140)
            plt.close(fig)

    def load_dataset(self):
        path = self.out / 'dataset.npz'
        if not path.exists():
            self.get_logger().warn(f'load_dataset is set but {path} does not exist; starting from scratch')
            return
        d = np.load(path)
        self.store[0].add(d['other'])
        self.store[1].add(d['table'])
        self.get_logger().info(f"Loaded {len(d['table'])} table and {len(d['other'])} other samples from {path}")
        if len(d['table']) >= self.cfg['min_positive_samples']:
            self.retrain()

    def shutdown(self):
        if self.saver is not None:
            self.saver.join()
        with self.lock:
            snap = self.snapshot(with_data=True) if self.labelled_frames else None
        if snap is not None:
            self.write_outputs(snap)


def main():
    rclpy.init()
    node = TableLearningNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
# Created by Antigravity Gemini Neon 4
# Checked and revised 16-12-2026
"""
ROS 2 Prolog Runtime Inference Node (T01.3)

Connects the SWI-Prolog ontology inference engine (environment_inference.pl +
robot_environment.owl) with live ROS 2 perception and navigation data:
  - Reads observed spatial fluents from the Knowledge Base (/kb/get_fluent_assertions)
    populated at runtime by the perception Behaviour Tree.
  - Subscribes to /gazebo/model_states to track TIAGo's live pose relative to
    environment objects (navigation/proximity context).
  - Runs Prolog inference over the Protégé OWL ontology to derive new runtime
    knowledge (object mobility categories, room membership, shared surfaces,
    class-level surface generalizations, and currently reachable movable objects).
  - Writes newly inferred fluents back to the Knowledge Base (/kb/update_kb) and
    publishes them as JSON on /prolog_inference/inferred_knowledge.
"""

import json
import math
import os
import subprocess
import threading

import rclpy
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from robot_swiss_knife_msgs.msg import Fluent, KnowledgeItem
from robot_swiss_knife_msgs.srv import GetFluentAssertions, UpdateKB
from std_msgs.msg import String


SPATIAL_RELATIONS = {'on', 'leftOf', 'rightOf', 'inShelfOf', 'mountedOn', 'locatedIn'}


class PrologInferenceNode(Node):
    def __init__(self):
        super().__init__('prolog_inference_node')

        share_dir = get_package_share_directory('world_symbolic_perception')
        default_prolog = os.path.join(
            share_dir,
            'prolog',
            'environment_inference.pl',
        )
        default_ontology = os.path.join(
            share_dir,
            'ontology',
            'robot_environment.owl',
        )
        self.declare_parameter('prolog_file', default_prolog)
        self.declare_parameter('ontology_file', default_ontology)
        self.declare_parameter('robot_name', 'tiago')
        self.declare_parameter('proximity_threshold_m', 1.5)
        self.declare_parameter('inference_period_s', 1.0)
        self.declare_parameter('kb_get_srv_name', '/kb/get_fluent_assertions')
        self.declare_parameter('kb_update_srv_name', '/kb/update_kb')
        self.declare_parameter('model_states_topic', '/gazebo/model_states')

        self.prolog_file = self.get_parameter('prolog_file').value
        self.ontology_file = self.get_parameter('ontology_file').value
        self.robot_name = self.get_parameter('robot_name').value
        self.proximity_threshold_m = float(self.get_parameter('proximity_threshold_m').value)
        self.inference_period_s = float(self.get_parameter('inference_period_s').value)
        kb_get_srv = self.get_parameter('kb_get_srv_name').value
        kb_update_srv = self.get_parameter('kb_update_srv_name').value
        model_states_topic = self.get_parameter('model_states_topic').value

        # Persistent SWI-Prolog process
        self._prolog_lock = threading.Lock()
        self._prolog_proc = None
        self._start_prolog_engine()

        # Runtime state
        self._known_inferences = set()
        self._known_relations = set()
        self._latest_near_objects = []
        self._last_sent_near_objects = None
        self._kb_poll_in_flight = False

        # ROS 2 interfaces
        self.inferred_pub = self.create_publisher(
            String, '/prolog_inference/inferred_knowledge', 10
        )
        self.model_states_sub = self.create_subscription(
            ModelStates, model_states_topic, self._model_states_cb, 10
        )
        self.kb_get_client = self.create_client(GetFluentAssertions, kb_get_srv)
        self.kb_update_client = self.create_client(UpdateKB, kb_update_srv)

        self.timer = self.create_timer(self.inference_period_s, self._inference_cycle_cb)
        self.get_logger().info(
            f'Prolog runtime inference node started (prolog={self.prolog_file}, '
            f'ontology={self.ontology_file}, '
            f'proximity_threshold={self.proximity_threshold_m} m)'
        )

    def _start_prolog_engine(self):
        if self.ontology_file:
            escaped_owl = self.ontology_file.replace('\\', '\\\\').replace("'", "\\'")
            goal = f"run_json_server('{escaped_owl}'), halt(0)"
        else:
            goal = 'run_json_server, halt(0)'
        cmd = [
            'swipl',
            '-q',
            '-s',
            self.prolog_file,
            '-g',
            goal,
            '-t',
            'halt(1)',
        ]
        self._prolog_proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        ready_line = self._prolog_proc.stdout.readline()
        if not ready_line:
            err = self._prolog_proc.stderr.read()
            raise RuntimeError(f'Failed to start SWI-Prolog engine: {err}')
        ready_msg = json.loads(ready_line)
        if ready_msg.get('status') != 'ready':
            raise RuntimeError(f'Unexpected SWI-Prolog startup response: {ready_msg}')
        triples = ready_msg.get('triples', 0)
        fmt = ready_msg.get('format', 'unknown')
        if triples == 0:
            raise RuntimeError(
                f'Ontology loaded 0 triples from {ready_msg.get("ontology")} (format={fmt})'
            )
        self.get_logger().info(
            f'SWI-Prolog ontology inference engine ready '
            f'(format={fmt}, triples={triples}, ontology={ready_msg.get("ontology")}).'
        )

    def _query_prolog(self, payload: dict) -> dict:
        with self._prolog_lock:
            if self._prolog_proc is None or self._prolog_proc.poll() is not None:
                raise RuntimeError('SWI-Prolog process is not running')
            self._prolog_proc.stdin.write(json.dumps(payload) + '\n')
            self._prolog_proc.stdin.flush()
            reply_line = self._prolog_proc.stdout.readline()
            if not reply_line:
                raise RuntimeError('SWI-Prolog closed stdout unexpectedly')
            return json.loads(reply_line)

    def _model_states_cb(self, msg: ModelStates):
        if self.robot_name not in msg.name:
            return
        robot_idx = msg.name.index(self.robot_name)
        robot_pos = msg.pose[robot_idx].position

        near_objs = []
        for name, pose in zip(msg.name, msg.pose):
            if name in (self.robot_name, 'ground_plane'):
                continue
            dx = pose.position.x - robot_pos.x
            dy = pose.position.y - robot_pos.y
            dist = math.hypot(dx, dy)
            if dist <= self.proximity_threshold_m:
                near_objs.append(name)

        self._latest_near_objects = sorted(near_objs)

    def _inference_cycle_cb(self):
        # 1. Push latest robot proximity from navigation/Gazebo poses into Prolog
        near_snapshot = list(self._latest_near_objects)
        if near_snapshot != self._last_sent_near_objects:
            try:
                self._query_prolog({
                    'cmd': 'set_robot_near',
                    'robot': self.robot_name,
                    'objects': near_snapshot,
                })
                self._last_sent_near_objects = near_snapshot
            except Exception as exc:
                self.get_logger().error(f'Prolog set_robot_near failed: {exc}')
                return

        # 2. Poll Knowledge Base for perception fluents if service is available
        if self.kb_get_client.service_is_ready() and not self._kb_poll_in_flight:
            self._kb_poll_in_flight = True
            req = GetFluentAssertions.Request()
            req.name = ''
            future = self.kb_get_client.call_async(req)
            future.add_done_callback(self._kb_get_done_cb)
        else:
            # Still run inference on navigation/proximity updates even if KB isn't up yet
            self._run_inference_and_publish()

    def _kb_get_done_cb(self, future):
        self._kb_poll_in_flight = False
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().warn(f'Failed to query KB fluents: {exc}')
            return

        for fluent in response.fluents:
            if fluent.name not in SPATIAL_RELATIONS or not fluent.params:
                continue
            subject = fluent.params[0].value
            relation = fluent.name
            obj = fluent.value
            key = (subject, relation, obj)
            if key not in self._known_relations:
                try:
                    self._query_prolog({
                        'cmd': 'assert_relation',
                        'subject': subject,
                        'relation': relation,
                        'object': obj,
                    })
                    self._known_relations.add(key)
                    self.get_logger().info(
                        f'Asserted perception fact into Prolog: {relation}({subject}, {obj})'
                    )
                except Exception as exc:
                    self.get_logger().error(f'Prolog assert_relation failed: {exc}')

        self._run_inference_and_publish()

    def _run_inference_and_publish(self):
        try:
            res = self._query_prolog({'cmd': 'infer'})
        except Exception as exc:
            self.get_logger().error(f'Prolog inference failed: {exc}')
            return

        if res.get('status') != 'ok':
            self.get_logger().error(f'Prolog inference error: {res.get("error")}')
            return

        inferences = res.get('inferences', [])
        new_fluents = []
        for item in inferences:
            sig = (
                item['fluent'],
                item['param_name'],
                item['param_value'],
                item['value'],
            )
            if sig not in self._known_inferences:
                self._known_inferences.add(sig)
                self.get_logger().info(
                    f"New runtime inference: {item['fluent']}("
                    f"{item['param_name']}={item['param_value']}) = {item['value']}"
                )
                f = Fluent()
                f.name = item['fluent']
                f.value = item['value']
                ki = KnowledgeItem()
                ki.name = item['param_name']
                ki.value = item['param_value']
                f.params.append(ki)
                new_fluents.append(f)

        if inferences:
            msg = String()
            msg.data = json.dumps(inferences)
            self.inferred_pub.publish(msg)

        if new_fluents and self.kb_update_client.service_is_ready():
            update_req = UpdateKB.Request()
            update_req.operation = UpdateKB.Request.INSERT
            update_req.fluents = new_fluents
            fut = self.kb_update_client.call_async(update_req)
            fut.add_done_callback(self._kb_update_done_cb)

    def _kb_update_done_cb(self, future):
        try:
            resp = future.result()
            if not resp.success:
                self.get_logger().warn('KB rejected inferred fluents update.')
        except Exception as exc:
            self.get_logger().warn(f'Failed to write inferred fluents to KB: {exc}')

    def destroy_node(self):
        if self._prolog_proc is not None and self._prolog_proc.poll() is None:
            try:
                self._prolog_proc.stdin.close()
                self._prolog_proc.wait(timeout=2.0)
            except Exception:
                self._prolog_proc.kill()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PrologInferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

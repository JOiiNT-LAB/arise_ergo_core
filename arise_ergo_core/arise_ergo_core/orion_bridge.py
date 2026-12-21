import queue
import threading
import rclpy
from rclpy.node import Node
import requests
from arise_ergo_msgs.msg import ErgoAlert, ErgoData, RebaScore, RULAScore
from arise_ergo_core.lib import hri_lib, orion_lib
from arise_ergo_core.body_tracker import BodyTracker

ORION_URL = "http://127.0.0.1:1026"
CORE_CONTEXT = "https://uri.etsi.org/ngsi-ld/v1/ngsi-ld-core-context.jsonld"

HEADERS_CREATE = {
    "Content-Type": "application/ld+json"   # ld+json accepts @context in the body
}

HEADERS_APPEND = {
    "Content-Type": "application/json"      # core @context is implied, no @context in the body
}
FIELDS = [
    "left_arm_angle", "right_arm_angle",
    "left_arm_abduction_angle", "right_arm_abduction_angle",
    "left_elbow_angle", "right_elbow_angle",
    "left_wrist_angle", "right_wrist_angle",
    "neck_angle", "neck_frontal_angle", "neck_bending_angle",
    "trunk_angle", "trunk_bending_angle", "trunk_twisting_angle",
    "left_arm_outline_angle", "right_arm_outline_angle",
    "left_arm_midline_angle", "right_arm_midline_angle",
    "left_shoulder_angle", "right_shoulder_angle",
    "left_leg_angle", "right_leg_angle",
    "left_knee_angle", "right_knee_angle",
    "external_load", "speed"
]
# Validity flags and in_view (ErgoData), sent as booleans.
FLAGS = list(orion_lib.FLAGS)


class OrionBridge(Node):
    """Mirrors the ergonomic data of every tracked body into Orion-LD.

    One NGSI-LD entity per body, urn:ngsi-ld:ErgoData:<body_id>, created on the
    first sample of that body and then updated in place. Besides the joint
    angles of ergo_data it carries the latest RULA/REBA partial scores
    (rula_*, reba_*) and the alert state (alert_level, alert_description), so
    risk can be charted next to the angles. The scores are merged into each
    ergo_data sample: one Orion update (and one CrateDB row) per sample.

    With the parameter `entity_name` set (single_body mode), every body is written
    to the same entity, urn:ngsi-ld:ErgoData:<entity_name>: the tracker may change
    the id of the one person followed, but Orion keeps a single entity for them.

    With the parameter `tenant` set, every request carries `NGSILD-Tenant: <tenant>`
    (empty: Orion's default tenant). QuantumLeap then stores the history in the
    CrateDB schema mt<tenant>.

    When a body is lost, its entity gets one last update with in_view and every
    validity flag false (orion_lib.out_of_view): the history then shows when the
    person left the view, not just a gap in the rows.
    """

    def __init__(self):
        super().__init__('orion_bridge')
        self.session = requests.Session()
        # Bounded queue: if Orion slows down, drop the oldest samples instead
        # of blocking the DDS callback or growing memory unbounded.
        self.queue = queue.Queue(maxsize=10)
        # Entities known to exist in Orion; only touched by the worker thread.
        self.created = set()
        self.subs = {}
        self.scores = orion_lib.LatestScores()
        self.declare_parameter('entity_name', '')
        tenant = self.declare_parameter('tenant', '').value
        if tenant:
            self.session.headers['NGSILD-Tenant'] = tenant
        self.worker = threading.Thread(target=self._worker_loop, daemon=True)
        self.worker.start()

        self.tracker = BodyTracker(self, self._add_body, self._remove_body)
        self.get_logger().info(
            f"Bridge started — mirroring {hri_lib.body_topic('<body_id>', hri_lib.ERGO_DATA)}"
            f" to {ORION_URL}, tenant '{tenant or 'default'}'")

    def _entity_id(self, body_id):
        name = self.get_parameter('entity_name').value
        return hri_lib.entity_id(name or body_id)

    def _add_body(self, body_id):
        self.subs[body_id] = [
            self.create_subscription(
                ErgoData, hri_lib.body_topic(body_id, hri_lib.ERGO_DATA),
                lambda msg: self._on_message(body_id, msg), 10),
            self._score_subscription(
                RULAScore, hri_lib.RULA_SCORE, orion_lib.RULA_PREFIX, body_id),
            self._score_subscription(
                RebaScore, hri_lib.REBA_SCORE, orion_lib.REBA_PREFIX, body_id),
            self._score_subscription(
                ErgoAlert, hri_lib.ERGO_ALERT, orion_lib.ALERT_PREFIX, body_id),
        ]

    def _score_subscription(self, msg_type, topic, prefix, body_id):
        def on_score(msg):
            self.scores.update(body_id, orion_lib.prefixed_attributes(
                prefix, {name: getattr(msg, name)
                         for name in msg.get_fields_and_field_types()}))
        return self.create_subscription(
            msg_type, hri_lib.body_topic(body_id, topic), on_score, 10)

    def _remove_body(self, body_id):
        # The entity stays in Orion (its history is in CrateDB): mark it out of view
        # and stop updating it.
        subs = self.subs.pop(body_id, None)
        for sub in subs or []:
            self.destroy_subscription(sub)
        self.scores.drop(body_id)
        if subs is not None:
            self._enqueue(body_id, orion_lib.out_of_view())

    def _on_message(self, body_id, msg):
        payload = {field: float(getattr(msg, field)) for field in FIELDS}
        payload.update({field: bool(getattr(msg, field)) for field in FLAGS})
        payload.update({field: str(getattr(msg, field)) for field in orion_lib.TEXTS})
        payload.update(self.scores.get(body_id))
        self._enqueue(body_id, payload)

    def _enqueue(self, body_id, payload):
        item = (body_id, payload)
        try:
            self.queue.put_nowait(item)
        except queue.Full:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                pass
            self.queue.put_nowait(item)

    def _ensure_entity(self, entity_id):
        """Creates the entity if needed; False if Orion could not be reached."""
        if entity_id in self.created:
            return True
        entity = {
            "id": entity_id,
            "type": "ErgoData",
            "@context": [CORE_CONTEXT],
        }
        for field in FIELDS:
            entity[field] = {"type": "Property", "value": 0.0}
        for field in FLAGS:
            entity[field] = {"type": "Property", "value": False}
        for field in orion_lib.TEXTS:
            entity[field] = {"type": "Property", "value": ""}
        try:
            r = self.session.post(
                f"{ORION_URL}/ngsi-ld/v1/entities",
                json=entity,
                headers=HEADERS_CREATE,
                timeout=5,
            )
        except requests.RequestException as e:
            self.get_logger().warning(f"Orion unreachable: {e}", throttle_duration_sec=10.0)
            return False
        if r.status_code in (201, 409):
            self.get_logger().info(f"Entity {entity_id} ready ({r.status_code})")
            self.created.add(entity_id)
            return True
        self.get_logger().warning(f"Entity creation failed: {r.status_code} — {r.text}",
                                  throttle_duration_sec=10.0)
        return False

    def _worker_loop(self):
        while True:
            body_id, payload = self.queue.get()
            entity_id = self._entity_id(body_id)
            if not self._ensure_entity(entity_id):
                continue
            body = {field: {"type": "Property", "value": v} for field, v in payload.items()}
            try:
                # POST /attrs (append) rather than PATCH: PATCH refuses attributes the
                # entity does not have yet, e.g. the scores on an entity created before
                # they were mirrored, or the first sample before any score arrived.
                r = self.session.post(
                    f"{ORION_URL}/ngsi-ld/v1/entities/{entity_id}/attrs",
                    json=body,
                    headers=HEADERS_APPEND,
                    timeout=5,
                )
                if r.status_code == 404:
                    # Entity deleted behind our back (e.g. Orion restarted without
                    # persistence): recreate it on the next sample.
                    self.created.discard(entity_id)
                elif r.status_code >= 300:
                    self.get_logger().warning(f"Orion ← {r.status_code}: {r.text}",
                                              throttle_duration_sec=10.0)
            except requests.RequestException as e:
                self.get_logger().warning(f"Update failed: {e}", throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    node = OrionBridge()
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

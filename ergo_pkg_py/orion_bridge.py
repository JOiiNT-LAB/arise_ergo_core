import queue
import threading
import rclpy
from rclpy.node import Node
import requests
from hri_ergonomics_msgs.msg import ErgoData
from lib import hri_lib
from ergo_pkg_py.body_tracker import BodyTracker

ORION_URL = "http://127.0.0.1:1026"
CORE_CONTEXT = "https://uri.etsi.org/ngsi-ld/v1/ngsi-ld-core-context.jsonld"

HEADERS_CREATE = {
    "Content-Type": "application/ld+json"   # ld+json accepts @context in the body
}

HEADERS_PATCH = {
    "Content-Type": "application/json"      # this stays the same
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


class OrionBridge(Node):
    """Mirrors the ergo_data of every tracked body into Orion-LD.

    One NGSI-LD entity per body, urn:ngsi-ld:ErgoData:<body_id>, created on the
    first sample of that body and then updated in place.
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
        self.worker = threading.Thread(target=self._worker_loop, daemon=True)
        self.worker.start()

        self.tracker = BodyTracker(self, self._add_body, self._remove_body)
        self.get_logger().info(
            f"Bridge started — mirroring {hri_lib.body_topic('<body_id>', hri_lib.ERGO_DATA)}")

    def _add_body(self, body_id):
        self.subs[body_id] = self.create_subscription(
            ErgoData, hri_lib.body_topic(body_id, hri_lib.ERGO_DATA),
            lambda msg: self._on_message(body_id, msg), 10)

    def _remove_body(self, body_id):
        # The entity stays in Orion (its history is in CrateDB); only stop updating it.
        sub = self.subs.pop(body_id, None)
        if sub is not None:
            self.destroy_subscription(sub)

    def _on_message(self, body_id, msg):
        payload = {field: float(getattr(msg, field)) for field in FIELDS}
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
            entity_id = hri_lib.entity_id(body_id)
            if not self._ensure_entity(entity_id):
                continue
            body = {field: {"type": "Property", "value": v} for field, v in payload.items()}
            try:
                r = self.session.patch(
                    f"{ORION_URL}/ngsi-ld/v1/entities/{entity_id}/attrs",
                    json=body,
                    headers=HEADERS_PATCH,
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
                self.get_logger().warning(f"PATCH failed: {e}", throttle_duration_sec=10.0)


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

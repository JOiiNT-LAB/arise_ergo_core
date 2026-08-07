import queue
import threading
import time

import rclpy
from rclpy.node import Node
import requests
from jntlb_fwk_msgs.msg import ErgoData

ORION_URL = "http://127.0.0.1:1026"
ENTITY_ID = "urn:ngsi-ld:ErgoData:001"
CORE_CONTEXT = "https://uri.etsi.org/ngsi-ld/v1/ngsi-ld-core-context.jsonld"

HEADERS_CREATE = {
    "Content-Type": "application/ld+json"   # ld+json accetta @context nel body
}

HEADERS_PATCH = {
    "Content-Type": "application/json"      # questo resta uguale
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
    def __init__(self):
        super().__init__('orion_bridge')
        self.session = requests.Session()
        # Coda limitata: se Orion rallenta, scartiamo i campioni più vecchi
        # invece di bloccare il callback DDS o far crescere la memoria all'infinito.
        self.queue = queue.Queue(maxsize=10)
        self.worker = threading.Thread(target=self._worker_loop, daemon=True)
        self.worker.start()

        self._ensure_entity_with_retry()
        self.sub = self.create_subscription(ErgoData, '/ergo_data', self._on_message, 10)
        self.get_logger().info("Bridge avviato — in ascolto su /ergo_data")

    def _ensure_entity_with_retry(self):
        entity = {
            "id": ENTITY_ID,
            "type": "ErgoData",
            "@context": [CORE_CONTEXT],
        }
        for field in FIELDS:
            entity[field] = {"type": "Property", "value": 0.0}

        delay = 1.0
        while rclpy.ok():
            try:
                r = self.session.post(
                    f"{ORION_URL}/ngsi-ld/v1/entities",
                    json=entity,
                    headers=HEADERS_CREATE,
                    timeout=5,
                )
                if r.status_code in (201, 409):
                    self.get_logger().info(f"Entità pronta ({r.status_code})")
                    return
                self.get_logger().warning(f"Creazione entità fallita: {r.status_code} — {r.text}")
            except requests.RequestException as e:
                self.get_logger().warning(f"Orion non raggiungibile, riprovo tra {delay:.0f}s: {e}")
            time.sleep(delay)
            delay = min(delay * 2, 30.0)

    def _on_message(self, msg):
        payload = {field: float(getattr(msg, field)) for field in FIELDS}
        try:
            self.queue.put_nowait(payload)
        except queue.Full:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                pass
            self.queue.put_nowait(payload)

    def _worker_loop(self):
        while True:
            payload = self.queue.get()
            body = {field: {"type": "Property", "value": v} for field, v in payload.items()}
            try:
                r = self.session.patch(
                    f"{ORION_URL}/ngsi-ld/v1/entities/{ENTITY_ID}/attrs",
                    json=body,
                    headers=HEADERS_PATCH,
                    timeout=5,
                )
                if r.status_code >= 300:
                    self.get_logger().warning(f"Orion ← {r.status_code}: {r.text}")
            except requests.RequestException as e:
                self.get_logger().warning(f"PATCH fallita: {e}")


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

import rclpy
from rclpy.node import Node
import requests
from jntlb_fwk_msgs.msg import ErgoData

ORION_URL = "http://127.0.0.1:1026"
ENTITY_ID = "urn:ngsi-ld:ErgoData:001"

# DOPO (corretto)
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
        self.create_orion_entity()
        self.sub = self.create_subscription(ErgoData, '/ergo_data', self.callback, 10)
        self.get_logger().info("Bridge avviato — in ascolto su /ergo_data")

    def create_orion_entity(self):
        entity = {
            "id": ENTITY_ID,
            "type": "ErgoData",
            "@context": ["https://uri.etsi.org/ngsi-ld/v1/ngsi-ld-core-context.jsonld"],
        }
        for field in FIELDS:
            entity[field] = {"type": "Property", "value": 0.0}

        r = requests.post(f"{ORION_URL}/ngsi-ld/v1/entities", json=entity, headers=HEADERS_CREATE)
        if r.status_code in (201, 409):
            self.get_logger().info(f"Entità pronta ({r.status_code})")
        else:
            self.get_logger().error(f"Errore creazione: {r.status_code} — {r.text}")

    def callback(self, msg):
        payload = {
            field: {"type": "Property", "value": float(getattr(msg, field, 0.0))}
            for field in FIELDS
        }
        try:
            r = requests.patch(
                f"{ORION_URL}/ngsi-ld/v1/entities/{ENTITY_ID}/attrs",
                json=payload,
                headers=HEADERS_PATCH
            )
            self.get_logger().info(f"Orion ← {r.status_code}")
        except Exception as e:
            self.get_logger().warning(f"Errore: {e}")

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(OrionBridge())

if __name__ == '__main__':
    main()
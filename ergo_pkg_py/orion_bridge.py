import rclpy
from rclpy.node import Node
import requests
from jntlb_fwk_msgs.msg import ErgoData

ORION_URL = "http://127.0.0.1:1026"
ENTITY_ID = "urn:ngsi-ld:ErgoData:001"
HEADERS_CREATE = {
    "Content-Type": "application/json",
    "Link": '<https://uri.etsi.org/ngsi-ld/v1/ngsi-ld-core-context.jsonld>; rel="http://www.w3.org/ns/json-ld#context"; type="application/ld+json"'
}
HEADERS_PATCH = {"Content-Type": "application/json"}

class OrionBridge(Node):
    def __init__(self):
        super().__init__('orion_bridge')
        self.create_orion_entity()
        self.sub = self.create_subscription(ErgoData, '/ergo_data', self.callback, 10)
        self.get_logger().info("Bridge Orion avviato, in ascolto su /ergo_data")

    def create_orion_entity(self):
        entity = {
            "id": ENTITY_ID,
            "type": "ErgoData",
            "@context": ["https://uri.etsi.org/ngsi-ld/v1/ngsi-ld-core-context.jsonld"],
            "neck_angle":           {"type": "Property", "value": 0.0},
            "trunk_angle":          {"type": "Property", "value": 0.0},
            "trunk_bending_angle":  {"type": "Property", "value": 0.0},
            "trunk_twisting_angle": {"type": "Property", "value": 0.0},
            "left_arm_angle":       {"type": "Property", "value": 0.0},
            "right_arm_angle":      {"type": "Property", "value": 0.0},
            "left_elbow_angle":     {"type": "Property", "value": 0.0},
            "right_elbow_angle":    {"type": "Property", "value": 0.0},
            "left_shoulder_angle":  {"type": "Property", "value": 0.0},
            "right_shoulder_angle": {"type": "Property", "value": 0.0},
            "speed":                {"type": "Property", "value": 0.0}
        }
        try:
            r = requests.post(
                f"{ORION_URL}/ngsi-ld/v1/entities",
                json=entity,
                headers=HEADERS_CREATE
            )
            if r.status_code in (201, 409):  # 409 = già esiste, va bene
                self.get_logger().info(f"Entità pronta: {r.status_code}")
            else:
                self.get_logger().error(f"Errore creazione entità: {r.status_code} {r.text}")
        except Exception as e:
            self.get_logger().warning(f"Orion non raggiungibile: {e}")

    def callback(self, msg):
        payload = {
            "neck_angle":           {"type": "Property", "value": float(msg.neck_angle)},
            "trunk_angle":          {"type": "Property", "value": float(msg.trunk_angle)},
            "trunk_bending_angle":  {"type": "Property", "value": float(msg.trunk_bending_angle)},
            "trunk_twisting_angle": {"type": "Property", "value": float(msg.trunk_twisting_angle)},
            "left_arm_angle":       {"type": "Property", "value": float(msg.left_arm_angle)},
            "right_arm_angle":      {"type": "Property", "value": float(msg.right_arm_angle)},
            "left_elbow_angle":     {"type": "Property", "value": float(msg.left_elbow_angle)},
            "right_elbow_angle":    {"type": "Property", "value": float(msg.right_elbow_angle)},
            "left_shoulder_angle":  {"type": "Property", "value": float(msg.left_shoulder_angle)},
            "right_shoulder_angle": {"type": "Property", "value": float(msg.right_shoulder_angle)},
            "speed":                {"type": "Property", "value": float(msg.speed)}
        }
        try:
            r = requests.patch(
                f"{ORION_URL}/ngsi-ld/v1/entities/{ENTITY_ID}/attrs",
                json=payload,
                headers=HEADERS_PATCH
            )
            self.get_logger().debug(f"Orion PATCH: {r.status_code}")
        except Exception as e:
            self.get_logger().warning(f"Errore Orion: {e}")

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(OrionBridge())

if __name__ == '__main__':
    main()
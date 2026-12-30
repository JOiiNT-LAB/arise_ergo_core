import rclpy
from rclpy.node import Node
from arise_ergo_msgs.msg import ErgoAlert, ErgoData, ErgoRecord, RebaScore, RULAScore
from arise_ergo_core.lib import hri_lib
from arise_ergo_core.lib.posture_lib import VALIDITY_FIELDS
from arise_ergo_core.body_tracker import BodyTracker


class RecordPublisher(Node):
    """Publishes the ergonomic state of the person followed on one fixed topic.

    For Orion-LD's DDS Enabler, which maps a fixed topic name to one NGSI-LD
    attribute: the per-body topics (/humans/bodies/<random id>/...) cannot be
    mapped, and a rare topic such as ergo_alert loses its samples while the
    Enabler resolves the type. So at every ergo_data sample of a body this node
    publishes one ErgoRecord on `record_topic` (default
    /arise_ergo/operator/ergo_record) with the angles and the latest RULA, REBA
    and alert of that body: a score is at most one cycle older than the angles.

    The record is published straight on `fiware_domain` (default 50, where
    arise_fiware's DDS Enabler listens) through a second ROS context, so the
    project keeps its own domain. Not through a DDS Router: the Enabler needs
    the type from the writer itself, and behind a router it stays
    "uninitialized" (validation-v2.md). fiware_domain -1: the node's own domain.

    When a body is lost, one last record repeats its last sample with in_view and
    every validity flag false, so the history shows when the person left the view.

    Meant for single_body mode (tracked_topic /humans/bodies/selected): with
    several bodies, their records would share the one topic.
    """

    def __init__(self, **kwargs):
        super().__init__('record_publisher', **kwargs)
        topic = self.declare_parameter(
            'record_topic', '/arise_ergo/operator/ergo_record').value
        domain = self.declare_parameter('fiware_domain', 50).value
        self.fiware_node = self
        if domain >= 0:
            self.fiware_context = rclpy.Context()
            rclpy.init(context=self.fiware_context, domain_id=domain)
            self.fiware_node = Node('record_publisher_fiware', context=self.fiware_context)
        self.publisher = self.fiware_node.create_publisher(ErgoRecord, topic, 10)
        # body_id -> {"subs": [...], "rula": msg, "reba": msg, "alert": msg}
        self.bodies = {}
        self.tracker = BodyTracker(self, self._add_body, self._remove_body)
        self.get_logger().info(
            f"Publishing the record of the person followed on {topic}, "
            f"domain {domain if domain >= 0 else 'of this node'}")

    def destroy_node(self):
        if self.fiware_node is not self:
            self.fiware_node.destroy_node()
            self.fiware_context.try_shutdown()
        super().destroy_node()

    def _add_body(self, body_id):
        body = {"rula": RULAScore(), "reba": RebaScore(), "alert": ErgoAlert(), "ergo": None}

        def keep(key):
            return lambda msg: body.__setitem__(key, msg)
        body["subs"] = [
            self.create_subscription(
                RULAScore, hri_lib.body_topic(body_id, hri_lib.RULA_SCORE), keep("rula"), 10),
            self.create_subscription(
                RebaScore, hri_lib.body_topic(body_id, hri_lib.REBA_SCORE), keep("reba"), 10),
            self.create_subscription(
                ErgoAlert, hri_lib.body_topic(body_id, hri_lib.ERGO_ALERT), keep("alert"), 10),
            self.create_subscription(
                ErgoData, hri_lib.body_topic(body_id, hri_lib.ERGO_DATA),
                lambda msg: self._on_ergo(body, msg), 10),
        ]
        self.bodies[body_id] = body

    def _remove_body(self, body_id):
        body = self.bodies.pop(body_id, {})
        for sub in body.get("subs", []):
            self.destroy_subscription(sub)
        last = body.get("ergo")
        if last is not None:
            for field in VALIDITY_FIELDS + ("in_view",):
                setattr(last, field, False)
            last.header.stamp = self.get_clock().now().to_msg()
            self._on_ergo(body, last)

    def _on_ergo(self, body, msg):
        body["ergo"] = msg
        self.publisher.publish(ErgoRecord(
            header=msg.header, ergo=msg,
            rula=body["rula"], reba=body["reba"], alert=body["alert"]))


def main(args=None):
    rclpy.init(args=args)
    node = RecordPublisher()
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

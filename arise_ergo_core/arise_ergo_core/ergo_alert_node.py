import rclpy
from arise_ergo_core.lib import alert_lib, hri_lib
from rclpy.node import Node
from arise_ergo_msgs.msg import ErgoAlert, RULAScore
from arise_ergo_core.body_tracker import BodyTracker


class ErgoAlertNode(Node):
    """Classifies the RULA score of every tracked body into alert levels.

    /humans/bodies/<body_id>/rula_score -> /humans/bodies/<body_id>/ergo_alert,
    published only when that body's level changes (edge-triggered). A score that is not
    valid (some angle not measured) never lowers the level (alert_lib.next_level).
    """

    def __init__(self):
        super().__init__('ergo_alert_node')

        self.declare_parameter('warning_threshold', alert_lib.WARNING_THRESHOLD)
        self.declare_parameter('critical_threshold', alert_lib.CRITICAL_THRESHOLD)

        self.bodies = {}
        self.last_level = {}
        self.tracker = BodyTracker(self, self._add_body, self._remove_body)

    def _add_body(self, body_id):
        pub = self.create_publisher(
            ErgoAlert, hri_lib.body_topic(body_id, hri_lib.ERGO_ALERT), 10)
        sub = self.create_subscription(
            RULAScore, hri_lib.body_topic(body_id, hri_lib.RULA_SCORE),
            lambda msg: self.rula_score_callback(body_id, msg), 10)
        self.bodies[body_id] = (sub, pub)

    def _remove_body(self, body_id):
        entry = self.bodies.pop(body_id, None)
        self.last_level.pop(body_id, None)
        if entry is not None:
            self.destroy_subscription(entry[0])
            self.destroy_publisher(entry[1])

    def rula_score_callback(self, body_id, msg):
        if body_id not in self.bodies:
            return
        warning_threshold = self.get_parameter('warning_threshold').value
        critical_threshold = self.get_parameter('critical_threshold').value

        last = self.last_level.get(body_id)
        level = alert_lib.next_level(
            alert_lib.classify_alert_level(msg.full, warning_threshold, critical_threshold),
            msg.valid, last)

        if level == last:
            return
        self.last_level[body_id] = level

        alert_msg = ErgoAlert()
        alert_msg.header = msg.header
        alert_msg.level = level
        alert_msg.description = alert_lib.LEVEL_DESCRIPTIONS[level]
        alert_msg.rula_score = msg.full
        self.bodies[body_id][1].publish(alert_msg)

        self.get_logger().info(
            f"Ergo alert [{body_id}] -> {alert_msg.description} (RULA={msg.full})")


def main(args=None):
    rclpy.init(args=args)

    node = ErgoAlertNode()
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

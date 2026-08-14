import rclpy
from lib import alert_lib
from rclpy.node import Node
from jntlb_fwk_msgs.msg import ErgoAlert, RULAScore


class ErgoAlertNode(Node):

    def __init__(self):
        super().__init__('ergo_alert_node')

        self.declare_parameter('warning_threshold', 5)
        self.declare_parameter('critical_threshold', 7)

        self.subscription = self.create_subscription(
            RULAScore,
            '/rula_score',
            self.rula_score_callback,
            10
        )

        self.alert_pub = self.create_publisher(ErgoAlert, '/ergo_alert', 10)

        self.last_level = None

    def rula_score_callback(self, msg):
        warning_threshold = self.get_parameter('warning_threshold').value
        critical_threshold = self.get_parameter('critical_threshold').value

        level = alert_lib.classify_alert_level(msg.full, warning_threshold, critical_threshold)

        if level == self.last_level:
            return
        self.last_level = level

        alert_msg = ErgoAlert()
        alert_msg.level = level
        alert_msg.description = alert_lib.LEVEL_DESCRIPTIONS[level]
        alert_msg.rula_score = msg.full
        self.alert_pub.publish(alert_msg)

        self.get_logger().info(f"Ergo alert -> {alert_msg.description} (RULA={msg.full})")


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

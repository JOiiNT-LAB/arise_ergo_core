import rclpy
from arise_ergo_core.lib import hri_lib
from arise_ergo_core.lib import rula_lib as rl
from rclpy.node import Node
from arise_ergo_msgs.msg import ErgoData, RULAScore
from arise_ergo_core.body_tracker import BodyTracker


class RulaCalculator(Node):
    """Computes the RULA score of every tracked body.

    /humans/bodies/<body_id>/ergo_data -> /humans/bodies/<body_id>/rula_score
    """

    def __init__(self):
        super().__init__('rula_calculator')
        self.bodies = {}
        self.tracker = BodyTracker(self, self._add_body, self._remove_body)

    def _add_body(self, body_id):
        pub = self.create_publisher(
            RULAScore, hri_lib.body_topic(body_id, hri_lib.RULA_SCORE), 10)
        static = rl.StaticPosture()
        sub = self.create_subscription(
            ErgoData, hri_lib.body_topic(body_id, hri_lib.ERGO_DATA),
            lambda msg: self._publish_score(pub, static, msg), 10)
        self.bodies[body_id] = (sub, pub)

    def _publish_score(self, pub, static, ergo_msg):
        t = ergo_msg.header.stamp.sec + ergo_msg.header.stamp.nanosec * 1e-9
        muscle_use = 1 if static.update(t, ergo_msg) else 0
        score = rl.compute_score(ergo_msg, muscle_use)
        score.header = ergo_msg.header
        pub.publish(score)

    def _remove_body(self, body_id):
        entry = self.bodies.pop(body_id, None)
        if entry is not None:
            self.destroy_subscription(entry[0])
            self.destroy_publisher(entry[1])


def main(args=None):
    rclpy.init(args=args)

    node = RulaCalculator()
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

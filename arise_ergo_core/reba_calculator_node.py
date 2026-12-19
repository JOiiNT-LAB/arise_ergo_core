import rclpy
from arise_ergo_core.lib import hri_lib
from arise_ergo_core.lib import reba_lib as rb
from rclpy.node import Node
from arise_ergo_msgs.msg import ErgoData, RebaScore
from arise_ergo_core.body_tracker import BodyTracker


class RebaCalculator(Node):
    """Computes the REBA score of every tracked body.

    /humans/bodies/<body_id>/ergo_data -> /humans/bodies/<body_id>/reba_score
    """

    def __init__(self):
        super().__init__('reba_calculator')
        self.bodies = {}
        self.tracker = BodyTracker(self, self._add_body, self._remove_body)

    def _add_body(self, body_id):
        pub = self.create_publisher(
            RebaScore, hri_lib.body_topic(body_id, hri_lib.REBA_SCORE), 10)
        sub = self.create_subscription(
            ErgoData, hri_lib.body_topic(body_id, hri_lib.ERGO_DATA),
            lambda msg: self._publish_score(pub, msg), 10)
        self.bodies[body_id] = (sub, pub)

    def _publish_score(self, pub, ergo_msg):
        score = rb.compute_score(ergo_msg)
        score.header = ergo_msg.header
        pub.publish(score)

    def _remove_body(self, body_id):
        entry = self.bodies.pop(body_id, None)
        if entry is not None:
            self.destroy_subscription(entry[0])
            self.destroy_publisher(entry[1])


def main(args=None):
    rclpy.init(args=args)

    node = RebaCalculator()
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
